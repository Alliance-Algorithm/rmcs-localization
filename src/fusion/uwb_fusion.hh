#pragma once

#include "common/lie.hh"

#include <Eigen/Geometry>

#include <cmath>
#include <optional>

namespace rmcs {

// 可选 UWB 位置融合插件（零 ROS 依赖，借鉴 z-localization uwb_fusion）：
// - 去重与单调性校验：过滤非有限值、乱序和重复保持样本
// - 杆臂与外参投影：将 UWB 天线位置转为 world -> odom 右乘切空间下的观测与信息矩阵，
//   可直接送入 DriftFilter::update，由其可观子空间自动仅融合 2D/3D 位置约束
class UwbFusion {
public:
    struct Config {
        bool enabled{false};
        bool use_z{false};
        double position_sigma_xy{0.25};       // m
        double position_sigma_z{0.5};         // m
        double min_position_delta{1e-4};      // m，用于过滤 UWB 硬件保持重发
        double max_repeat_interval{0.5};      // s，超过此间隔即使位置不变也视为新样本
        Eigen::Vector3d antenna_in_base{Eigen::Vector3d::Zero()};
        Eigen::Isometry3d world_from_uwb{Eigen::Isometry3d::Identity()};
    };

    struct Sample {
        double timestamp{0.0};
        Eigen::Vector3d position_uwb{Eigen::Vector3d::Zero()};
    };

    struct Observation {
        Eigen::Isometry3f world_from_odom{Eigen::Isometry3f::Identity()};
        lie::Matrix6 information{lie::Matrix6::Zero()};
    };

    UwbFusion() = default;
    explicit UwbFusion(const Config& config)
        : config_{config} {}

    auto initialize(const Config& config) -> void {
        config_ = config;
        latest_.reset();
    }

    auto reset() -> void { latest_.reset(); }

    auto enabled() const -> bool { return config_.enabled; }

    auto latest() const -> const std::optional<Sample>& { return latest_; }

    // 接入一条原始 UWB 天线观测；无效、乱序或过快重复保持样本返回 false
    auto ingest(double timestamp, const Eigen::Vector3d& position_uwb) -> bool {
        if (!config_.enabled || !std::isfinite(timestamp) || !position_uwb.allFinite()) {
            return false;
        }
        if (latest_) {
            const double dt = timestamp - latest_->timestamp;
            if (dt <= 0.0) {
                return false;
            }
            const Eigen::Vector3d diff = position_uwb - latest_->position_uwb;
            const double delta = config_.use_z ? diff.norm() : diff.head<2>().norm();
            if (delta < config_.min_position_delta && dt < config_.max_repeat_interval) {
                return false;
            }
        }
        latest_ = Sample{timestamp, position_uwb};
        return true;
    }

    // 构造可供 DriftFilter::update 融合的观测（右乘扰动 [rx, ry, rz, tx, ty, tz]）
    auto build_observation(
        const Eigen::Isometry3f& estimated_world_from_odom,
        const Eigen::Isometry3f& odom_from_base) const -> std::optional<Observation> {
        if (!config_.enabled || !latest_) {
            return std::nullopt;
        }

        const Eigen::Isometry3d T_wo{estimated_world_from_odom.matrix().cast<double>()};
        const Eigen::Isometry3d T_ob{odom_from_base.matrix().cast<double>()};
        if (!T_wo.matrix().allFinite() || !T_ob.matrix().allFinite()) {
            return std::nullopt;
        }

        const Eigen::Vector3d antenna_odom = T_ob * config_.antenna_in_base;
        const Eigen::Vector3d predicted_world = T_wo * antenna_odom;
        const Eigen::Vector3d measured_world = config_.world_from_uwb * latest_->position_uwb;

        Eigen::Vector3d residual = measured_world - predicted_world;
        if (!config_.use_z) {
            residual.z() = 0.0;
        }

        // 在当前估计附近构造等效 world -> odom 观测：
        // (Translation(residual) * T_wo) * antenna_odom == measured_world (xy / xyz)
        const Eigen::Isometry3d measured_wo = Eigen::Translation3d{residual} * T_wo;

        // 位置残差对右乘扰动 d = [omega, v] 的雅可比：J = R_wo * [-[p_odom]_x, I_3]
        Eigen::Matrix<double, 3, 6> jacobian = Eigen::Matrix<double, 3, 6>::Zero();
        jacobian.leftCols<3>() = -T_wo.linear() * small_gicp::skew(antenna_odom);
        jacobian.rightCols<3>() = T_wo.linear();

        const double w_xy = 1.0 / (config_.position_sigma_xy * config_.position_sigma_xy);
        const double w_z =
            config_.use_z ? 1.0 / (config_.position_sigma_z * config_.position_sigma_z) : 0.0;
        const Eigen::Vector3d weights{w_xy, w_xy, w_z};
        const lie::Matrix6 information = jacobian.transpose() * weights.asDiagonal() * jacobian;

        return Observation{
            .world_from_odom = Eigen::Isometry3f{measured_wo.matrix().cast<float>()},
            .information = 0.5 * (information + information.transpose()),
        };
    }

private:
    Config config_{};
    std::optional<Sample> latest_;
};

} // namespace rmcs
