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
        double max_observation_sigma{}; // 平移可观性阈值 (m)
        double max_rotation_sigma{};    // 旋转可观性阈值 (rad)；<= 0 时回退到 max_observation_sigma
        std::vector<double> chi2_thresholds;
    };

    auto initialize(const Config& config) -> void {
        initial_rotation_sigma = config.initial_rotation_sigma;
        initial_translation_sigma = config.initial_translation_sigma;
        translation_drift_per_meter = config.translation_drift_per_meter;
        rotation_drift_per_meter = config.rotation_drift_per_meter;
        rotation_drift_per_radian = config.rotation_drift_per_radian;
        max_observation_sigma = config.max_observation_sigma;
        max_rotation_sigma =
            config.max_rotation_sigma > 0.0 ? config.max_rotation_sigma : config.max_observation_sigma;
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
        if (!information.allFinite() || !measured_world_from_odom.matrix().allFinite()) {
            return std::unexpected{Rejection{Rejection::Kind::WEAK, "non-finite observation"}};
        }

        // 用允许标准差 S = diag(σ_r, σ_r, σ_r, σ_t, σ_t, σ_t) 将信息矩阵无量纲化：
        // 在无量纲空间中，特征值 >= 1.0 严格等价于该方向观测标准差不超过阈值，避免 rad 与 m 量纲混用
        const Vector6 scale_vec = (Vector6{} << max_rotation_sigma, max_rotation_sigma,
                                   max_rotation_sigma, max_observation_sigma, max_observation_sigma,
                                   max_observation_sigma)
                                      .finished();
        const Vector6 inv_scale_vec = scale_vec.cwiseInverse();
        const Matrix6 sym_info = 0.5 * (information + information.transpose());
        const Matrix6 scaled_info =
            scale_vec.asDiagonal() * sym_info * scale_vec.asDiagonal();

        const Eigen::SelfAdjointEigenSolver<Matrix6> eigen{scaled_info};
        if (eigen.info() != Eigen::Success || !eigen.eigenvalues().allFinite()) {
            return std::unexpected{
                Rejection{Rejection::Kind::WEAK, "information eigendecomposition failed"}};
        }

        const auto observable = (eigen.eigenvalues().array() >= 1.0).count();
        if (observable == 0) {
            return std::unexpected{
                Rejection{Rejection::Kind::WEAK, "no observable direction"}};
        }

        // 特征值升序排列，可观方向位于尾部；原空间观测矩阵 H = V^T * S^-1，噪声协方差 R = Λ^-1
        const Eigen::MatrixXd basis = eigen.eigenvectors().rightCols(observable);
        const Eigen::MatrixXd H = basis.transpose() * inv_scale_vec.asDiagonal();
        const Eigen::VectorXd noise = eigen.eigenvalues().tail(observable).cwiseInverse();
        const Eigen::MatrixXd R = noise.asDiagonal();

        const Eigen::VectorXd innovation =
            H * lie::log(estimate.inverse() * to_double(measured_world_from_odom));
        const Eigen::MatrixXd S_mat = H * covariance * H.transpose() + R;
        const Eigen::LLT<Eigen::MatrixXd> innovation_covariance{0.5 * (S_mat + S_mat.transpose())};
        if (innovation_covariance.info() != Eigen::Success) {
            return std::unexpected{
                Rejection{Rejection::Kind::WEAK, "innovation covariance not positive definite"}};
        }

        const auto distance = innovation.dot(innovation_covariance.solve(innovation));
        const auto dof_index = static_cast<std::size_t>(observable - 1);
        const auto threshold =
            dof_index < chi2_thresholds.size() ? chi2_thresholds[dof_index] : chi2_thresholds.back();
        if (distance > threshold) {
            return std::unexpected{Rejection{
                Rejection::Kind::CONFLICT,
                std::format(
                    "mahalanobis distance {:.2f} exceeds {:.2f} ({} dof)", distance, threshold,
                    observable)}};
        }

        // K = P * H^T * S^-1，使用 Joseph 稳定形式更新并强制对称正定
        const Eigen::MatrixXd gain =
            innovation_covariance.solve(H * covariance).transpose();
        estimate = estimate * lie::exp(gain * innovation);
        const Matrix6 I_KH = Matrix6::Identity() - gain * H;
        const Matrix6 updated_cov = I_KH * covariance * I_KH.transpose() + gain * R * gain.transpose();
        covariance = 0.5 * (updated_cov + updated_cov.transpose());
        return Eigen::Isometry3f{estimate.matrix().cast<float>()};
    }

    auto current_covariance() const -> const Matrix6& { return covariance; }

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
    double max_rotation_sigma{};
    std::vector<double> chi2_thresholds; // 下标 k 对应 k + 1 个可观自由度

    Eigen::Isometry3d estimate{Eigen::Isometry3d::Identity()};
    Eigen::Isometry3d latest_odom_from_base{Eigen::Isometry3d::Identity()};
    Matrix6 covariance{Matrix6::Identity()};
};

} // namespace rmcs
