#include "localization/relocalizer.hh"
#include "util/parameter.hh"

#include <format>
#include <limits>
#include <numbers>

namespace rmcs {

auto Relocalizer::initialize(rclcpp::Node& node) -> void {
    auto p = util::quick_paramtetr_reader{node};

    registration.initialize(node, "relocalization.registration");

    map_radius = p("relocalization.map_radius", double{});
    scan_angle = p("relocalization.scan_angle", int{});
    coarse_iterations = p("relocalization.coarse_iterations", int{});
    precise_iterations = p("relocalization.precise_iterations", int{});
    score_threshold = p("relocalization.score_threshold", double{});
    accept_score_threshold = p("relocalization.accept_score_threshold", double{});
}

auto Relocalizer::relocalize(
    const PriorMap& map, const PointCloud& scan, const Eigen::Isometry3f& guess,
    const Eigen::Vector3f& odom_position) -> std::expected<Registration::Result, std::string> {
    latest_local_map = map.crop(guess * odom_position, map_radius);
    registration.register_map(*latest_local_map);
    registration.register_scan(scan);

    // 绕机器人位置旋转初值：开局时机器人位于 odom 原点，跟踪丢失时则已远离原点
    auto rotated_guess = [&](int angle) {
        const auto radian = static_cast<float>(angle) / 180.0f * std::numbers::pi_v<float>;
        return Eigen::Isometry3f{
            guess * Eigen::Translation3f{odom_position}
            * Eigen::AngleAxisf{radian, Eigen::Vector3f::UnitZ()}
            * Eigen::Translation3f{Eigen::Vector3f{-odom_position}}};
    };

    // 角度序列 0, +s, -s, +2s, -2s, ...，覆盖 [-180, 180]
    auto best_angle = 0;
    auto best_fitness = std::numeric_limits<double>::max();
    for (auto n = 1; scan_angle * n / 2 < 181; ++n) {
        const auto angle = scan_angle * (n / 2) * (n % 2 == 0 ? 1 : -1);
        const auto result = registration.match(rotated_guess(angle), coarse_iterations);
        if (result.fitness < best_fitness) {
            best_fitness = result.fitness;
            best_angle = angle;
        }
        if (result.fitness < score_threshold) {
            break;
        }
    }

    const auto result = registration.match(rotated_guess(best_angle), precise_iterations);
    return accept(result);
}

auto Relocalizer::refine(
    const PriorMap& map, const PointCloud& scan, const Eigen::Isometry3f& guess,
    const Eigen::Vector3f& odom_position) -> std::expected<Registration::Result, std::string> {
    latest_local_map = map.crop(guess * odom_position, map_radius);
    registration.register_map(*latest_local_map);
    registration.register_scan(scan);
    return accept(registration.match(guess, precise_iterations));
}

auto Relocalizer::accept(const Registration::Result& result) const
    -> std::expected<Registration::Result, std::string> {
    if (result.fitness > accept_score_threshold) {
        return std::unexpected{std::format(
            "fitness {:.4f} exceeds accept threshold {:.4f}", result.fitness,
            accept_score_threshold)};
    }
    return result;
}

} // namespace rmcs
