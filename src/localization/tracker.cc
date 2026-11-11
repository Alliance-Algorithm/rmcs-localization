#include "localization/tracker.hh"
#include "util/parameter.hh"

#include <format>

namespace rmcs {

auto Tracker::initialize(rclcpp::Node& node, const PriorMap& map) -> void {
    auto p = util::quick_paramtetr_reader{node};

    // 跟踪初值足够准，直接使用整张地图，kd-tree 只需在启动时构建一次
    registration.initialize(node, "tracking.registration");
    registration.register_map(map.cloud());

    iterations = p("tracking.iterations", int{});
    min_points = static_cast<std::size_t>(p("tracking.min_points", int{}));
    min_inlier_ratio = p("tracking.min_inlier_ratio", double{});
    max_fitness = p("tracking.max_fitness", double{});
    effective_points = p("tracking.effective_points", double{});
}

auto Tracker::track(const PointCloud& scan, const Eigen::Isometry3f& world_from_odom)
    -> std::expected<Observation, Rejection> {
    registration.register_scan(scan);
    const auto result = registration.match(world_from_odom, iterations);

    if (result.points < min_points) {
        return std::unexpected{Rejection{
            Rejection::Kind::WEAK,
            std::format("too few points, {} below {}", result.points, min_points)}};
    }

    const auto inlier_ratio =
        static_cast<double>(result.inliers) / static_cast<double>(result.points);
    if (inlier_ratio < min_inlier_ratio) {
        return std::unexpected{Rejection{
            Rejection::Kind::CONFLICT,
            std::format("inlier ratio {:.2f} below {:.2f}", inlier_ratio, min_inlier_ratio)}};
    }
    if (result.fitness > max_fitness) {
        return std::unexpected{Rejection{
            Rejection::Kind::CONFLICT,
            std::format("fitness {:.4f} exceeds {:.4f}", result.fitness, max_fitness)}};
    }

    // 以本次配准每自由度的残差方差归一 Hessian：配得越好，权重越高
    // 点之间强相关，按全部内点独立计会严重过度自信，故折算为 effective_points 个独立点
    const auto inliers = static_cast<double>(result.inliers);
    const auto residual_variance = 2.0 * result.error / (3.0 * inliers);
    return Observation{
        .world_from_odom = result.transformation,
        .information =
            Information{result.hessian * (effective_points / (inliers * residual_variance))},
    };
}

} // namespace rmcs
