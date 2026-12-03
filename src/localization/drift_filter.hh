#pragma once

#include "common/lie.hh"
#include "common/rejection.hh"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>

#include <cmath>
#include <expected>
#include <format>
#include <vector>

namespace rmcs {

// 漂移滤波：Point-LIO 短时准确，误差体现为 world -> odom 的缓慢漂移，故只估计这一个变换
// - 状态：world -> odom 及其右乘扰动 T * Exp(d) 下的协方差，切空间顺序 [rx, ry, rz, tx, ty, tz]
// - 预测：变换不变，协方差随机器人运动量增长，静止时不增长
// - 更新：只在观测可观的方向上施加约束，马氏距离超过对应自由度的卡方门限则拒绝
class DriftFilter {
public:
    using Vector6 = lie::Vector6;
    using Matrix6 = lie::Matrix6;

    // 角度单位均为 rad，距离单位均为 m
    struct Config {
        double initial_rotation_sigma{};
        double initial_translation_sigma{};
        double translation_drift_per_meter{};
        double rotation_drift_per_meter{};
        double rotation_drift_per_radian{};
        double max_observation_sigma{};
        std::vector<double> chi2_thresholds;
    };

    auto initialize(const Config& config) -> void {
        initial_rotation_sigma = config.initial_rotation_sigma;
        initial_translation_sigma = config.initial_translation_sigma;
        translation_drift_per_meter = config.translation_drift_per_meter;
        rotation_drift_per_meter = config.rotation_drift_per_meter;
        rotation_drift_per_radian = config.rotation_drift_per_radian;
        max_observation_sigma = config.max_observation_sigma;
        chi2_thresholds = config.chi2_thresholds;
    }

    // 以重定位结果重新初始化：旧估计建立在已失效的 world -> odom 上，不再保留
    auto reset(const Eigen::Isometry3f& world_from_odom, const Eigen::Isometry3f& odom_from_base)
        -> void {
        estimate = to_double(world_from_odom);
        latest_odom_from_base = to_double(odom_from_base);

        const auto r = initial_rotation_sigma * initial_rotation_sigma;
        const auto t = initial_translation_sigma * initial_translation_sigma;
        covariance = Matrix6{(Vector6{} << r, r, r, t, t, t).finished().asDiagonal()};
    }

    // 随机游走：方差随运动量线性增长；噪声定义在机器人处，经伴随映射到 world -> odom 的切空间
    // 每个跟踪周期都应调用，无论观测是否被接受，否则长时间旋转的累计角度会被低估
    auto predict(const Eigen::Isometry3f& odom_from_base) -> void {
        const auto current = to_double(odom_from_base);
        const auto motion = Eigen::Isometry3d{latest_odom_from_base.inverse() * current};
        latest_odom_from_base = current;

        const auto distance = motion.translation().norm();
        const auto angle = Eigen::AngleAxisd{motion.rotation()}.angle();

        const auto r = rotation_drift_per_meter * rotation_drift_per_meter * distance
                     + rotation_drift_per_radian * rotation_drift_per_radian * angle;
        const auto t = translation_drift_per_meter * translation_drift_per_meter * distance;
        const auto noise = Matrix6{(Vector6{} << r, r, r, t, t, t).finished().asDiagonal()};

        // world_from_odom * Exp(d) * odom_from_base = world_from_base * Exp(Ad(base_from_odom) * d)
        const auto adjoint = lie::adjoint(current);
        covariance += adjoint * noise * adjoint.transpose();
    }

    // 成功时返回融合后的 world -> odom
    auto update(const Eigen::Isometry3f& measured_world_from_odom, const Matrix6& information)
        -> std::expected<Eigen::Isometry3f, Rejection> {
        // 信息矩阵的特征方向中，标准差不超过 max_observation_sigma 的视为可观
        // 长墙、走廊等场景只丢弃弱方向，横向与 yaw 上的强约束照常使用
        const auto eigen = Eigen::SelfAdjointEigenSolver<Matrix6>{information};
        const auto min_information = 1.0 / (max_observation_sigma * max_observation_sigma);
        const auto observable = (eigen.eigenvalues().array() >= min_information).count();
        if (observable == 0) {
            return std::unexpected{
                Rejection{Rejection::Kind::WEAK, "no observable direction"}};
        }

        // 特征值升序排列，可观方向位于尾部；观测模型 z = V^T * d，噪声协方差 Λ^-1
        const auto basis = Eigen::MatrixXd{eigen.eigenvectors().rightCols(observable)};
        const auto noise = Eigen::VectorXd{eigen.eigenvalues().tail(observable).cwiseInverse()};
        const auto innovation = Eigen::VectorXd{
            basis.transpose() * lie::log(estimate.inverse() * to_double(measured_world_from_odom))};
        const auto innovation_covariance = Eigen::LLT<Eigen::MatrixXd>{
            basis.transpose() * covariance * basis + Eigen::MatrixXd{noise.asDiagonal()}};

        const auto distance = innovation.dot(innovation_covariance.solve(innovation));
        const auto threshold = chi2_thresholds[static_cast<std::size_t>(observable - 1)];
        if (distance > threshold) {
            return std::unexpected{Rejection{
                Rejection::Kind::CONFLICT,
                std::format(
                    "mahalanobis distance {:.2f} exceeds {:.2f} ({} dof)", distance, threshold,
                    observable)}};
        }

        // K = P * V * S^-1
        const auto gain = Eigen::MatrixXd{
            innovation_covariance.solve(basis.transpose() * covariance).transpose()};
        estimate = estimate * lie::exp(gain * innovation);
        covariance = Matrix6{(Matrix6::Identity() - gain * basis.transpose()) * covariance};
        return Eigen::Isometry3f{estimate.matrix().cast<float>()};
    }

private:
    static auto to_double(const Eigen::Isometry3f& transform) -> Eigen::Isometry3d {
        return Eigen::Isometry3d{transform.matrix().cast<double>()};
    }

    double initial_rotation_sigma{};
    double initial_translation_sigma{};
    double translation_drift_per_meter{};
    double rotation_drift_per_meter{};
    double rotation_drift_per_radian{};
    double max_observation_sigma{};
    std::vector<double> chi2_thresholds; // 下标 k 对应 k + 1 个可观自由度

    Eigen::Isometry3d estimate{Eigen::Isometry3d::Identity()};
    Eigen::Isometry3d latest_odom_from_base{Eigen::Isometry3d::Identity()};
    Matrix6 covariance{Matrix6::Identity()};
};

} // namespace rmcs
