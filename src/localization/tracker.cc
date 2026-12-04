#include "localization/tracker.hh"

#include <algorithm>
#include <cmath>
#include <format>

namespace rmcs {

namespace {

constexpr auto kMinResidualVariance = 1e-6; // 下限保护，防止零残差导致信息矩阵除零发散

} // namespace

auto Tracker::initialize(const Config& config, const PriorMap& map) -> void {
    config_ = config;
    // 跟踪初值足够准，直接使用整张地图，kd-tree 只需在启动时构建一次
    registration.initialize(config_.registration);
    registration.register_map(map.cloud());
}

auto Tracker::track(const PointCloud& scan, const Eigen::Isometry3f& world_from_odom)
    -> std::expected<Observation, Rejection> {
    registration.register_scan(scan);
    const auto result = registration.match(world_from_odom, config_.iterations);

    if (result.points < config_.min_points) {
        return std::unexpected{Rejection{
            Rejection::Kind::WEAK,
            std::format("too few points, {} below {}", result.points, config_.min_points)}};
    }

    const auto inlier_ratio =
        static_cast<double>(result.inliers) / static_cast<double>(result.points);
    if (inlier_ratio < config_.min_inlier_ratio) {
        return std::unexpected{Rejection{
            Rejection::Kind::CONFLICT,
            std::format("inlier ratio {:.2f} below {:.2f}", inlier_ratio, config_.min_inlier_ratio)}};
    }
    if (result.fitness > config_.max_fitness) {
        return std::unexpected{Rejection{
            Rejection::Kind::CONFLICT,
            std::format("fitness {:.4f} exceeds {:.4f}", result.fitness, config_.max_fitness)}};
    }

    // 以本次配准每自由度的残差方差归一 Hessian：配得越好，权重越高
    // 点之间强相关，按全部内点独立计会严重过度自信，故折算为 effective_points 个独立点
    if (result.inliers == 0 || !result.transformation.matrix().allFinite()
        || !result.hessian.allFinite() || !std::isfinite(result.error)) {
        return std::unexpected{
            Rejection{Rejection::Kind::WEAK, "invalid registration result or hessian"}};
    }
    const auto inliers = static_cast<double>(result.inliers);
    const auto residual_variance =
        std::max(kMinResidualVariance, 2.0 * result.error / (3.0 * inliers));
    return Observation{
        .world_from_odom = result.transformation,
        .information =
            Information{result.hessian * (config_.effective_points / (inliers * residual_variance))},
    };
}

} // namespace rmcs
