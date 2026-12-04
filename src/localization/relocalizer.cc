#include "localization/relocalizer.hh"
#include "registration/registration_quality.hh"

#include <format>
#include <limits>
#include <numbers>

namespace rmcs {

namespace {

auto inlier_ratio(const Registration::Result& result) -> double {
    return result.points > 0
             ? static_cast<double>(result.inliers) / static_cast<double>(result.points)
             : 0.0;
}

} // namespace

auto Relocalizer::initialize(const Config& config) -> void {
    registration.initialize(config.registration);
    cached_map = nullptr;
    cached_center.reset();

    map_radius = config.map_radius;
    scan_angle = config.scan_angle;
    coarse_iterations = config.coarse_iterations;
    precise_iterations = config.precise_iterations;
    score_threshold = config.score_threshold;
    accept_score_threshold = config.accept_score_threshold;
    min_inlier_ratio = config.min_inlier_ratio;
    max_condition_number = config.max_condition_number;
    require_full_rank = config.require_full_rank;
}

auto Relocalizer::ensure_local_map(const PriorMap& map, const Eigen::Vector3f& center) -> bool {
    // 候选中心位于上次缓存局部图的中心邻域内时直接复用 KD-Tree，避免全局重定位逐候选重复建树
    const auto reuse_threshold = static_cast<float>(0.25 * map_radius);
    if (cached_map == &map && cached_center && !latest_local_map->empty()
        && (*cached_center - center).norm() <= reuse_threshold) {
        return true;
    }

    latest_local_map = map.crop(center, map_radius);
    if (latest_local_map->empty()) {
        cached_map = nullptr;
        cached_center.reset();
        return false;
    }

    registration.register_map(*latest_local_map);
    cached_map = &map;
    cached_center = center;
    return true;
}

auto Relocalizer::relocalize(
    const PriorMap& map, const PointCloud& scan, const Eigen::Isometry3f& guess,
    const Eigen::Vector3f& odom_position) -> std::expected<Registration::Result, std::string> {
    if (scan.empty()) {
        return std::unexpected{std::string{"empty scan pointcloud"}};
    }
    if (!ensure_local_map(map, guess * odom_position)) {
        return std::unexpected{std::string{"empty local map around initial guess"}};
    }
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
    // 优先在满足内点率的候选中取 fitness 最优，避免极少内点的误匹配提前早停
    auto best_angle = 0;
    auto best_fitness = std::numeric_limits<double>::max();
    auto best_valid_angle = 0;
    auto best_valid_fitness = std::numeric_limits<double>::max();
    auto has_valid = false;
    for (auto n = 1; scan_angle * n / 2 < 181; ++n) {
        const auto angle = scan_angle * (n / 2) * (n % 2 == 0 ? 1 : -1);
        const auto result = registration.match(rotated_guess(angle), coarse_iterations);
        if (result.fitness < best_fitness) {
            best_fitness = result.fitness;
            best_angle = angle;
        }
        if (inlier_ratio(result) >= min_inlier_ratio) {
            has_valid = true;
            if (result.fitness < best_valid_fitness) {
                best_valid_fitness = result.fitness;
                best_valid_angle = angle;
            }
            if (result.fitness < score_threshold) {
                break;
            }
        }
    }

    const auto selected_angle = has_valid ? best_valid_angle : best_angle;
    const auto result = registration.match(rotated_guess(selected_angle), precise_iterations);
    return accept(result);
}

auto Relocalizer::refine(
    const PriorMap& map, const PointCloud& scan, const Eigen::Isometry3f& guess,
    const Eigen::Vector3f& odom_position) -> std::expected<Registration::Result, std::string> {
    if (scan.empty()) {
        return std::unexpected{std::string{"empty scan pointcloud"}};
    }
    if (!ensure_local_map(map, guess * odom_position)) {
        return std::unexpected{std::string{"empty local map around initial guess"}};
    }
    registration.register_scan(scan);
    return accept(registration.match(guess, precise_iterations));
}

auto Relocalizer::accept(const Registration::Result& result) const
    -> std::expected<Registration::Result, std::string> {
    const auto quality = evaluate_registration_quality(
        result,
        {
            .min_inlier_ratio = min_inlier_ratio,
            .max_fitness = accept_score_threshold,
            .max_condition_number = max_condition_number,
            .require_full_rank_for_anchor = require_full_rank,
        });
    if (!quality.anchor_valid) {
        return std::unexpected{quality.reason};
    }
    return result;
}

} // namespace rmcs
