#include "registration/scan_context.hh"
#include "util/parameter.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

namespace rmcs {

auto ScanContext::read_config(rclcpp::Node& node) -> Config {
    auto p = util::quick_paramtetr_reader{node};
    return {
        .rings = p("scan_context.rings", int{}),
        .sectors = p("scan_context.sectors", int{}),
        .max_radius = p("scan_context.max_radius", float{}),
        .min_height = p("scan_context.min_height", float{}),
        .max_height = p("scan_context.max_height", float{}),
        .base_height = p("scan_context.base_height", float{}),
    };
}

auto ScanContext::make(const PointCloud& cloud, const Eigen::Vector3f& origin, const Config& config)
    -> Descriptor {
    auto descriptor = Descriptor{Descriptor::Zero(config.rings, config.sectors)};
    constexpr auto two_pi = 2.0f * std::numbers::pi_v<float>;

    for (const auto& point : cloud) {
        const auto x = point.x - origin.x();
        const auto y = point.y - origin.y();
        const auto height = point.z - origin.z();
        const auto radius = std::hypot(x, y);
        if (radius >= config.max_radius || height < config.min_height
            || height > config.max_height) {
            continue;
        }

        const auto ring = static_cast<int>(radius / config.max_radius * config.rings);
        const auto angle = std::atan2(y, x) + std::numbers::pi_v<float>;
        const auto sector =
            std::min(static_cast<int>(angle / two_pi * config.sectors), config.sectors - 1);
        descriptor(ring, sector) = std::max(descriptor(ring, sector), height);
    }
    return descriptor;
}

auto ScanContext::compare(const Descriptor& query, const Descriptor& candidate)
    -> std::pair<float, int> {
    const auto sectors = static_cast<int>(query.cols());
    const auto query_norms = Eigen::VectorXf{query.colwise().norm()};
    const auto candidate_norms = Eigen::VectorXf{candidate.colwise().norm()};

    auto best_distance = std::numeric_limits<float>::max();
    auto best_shift = 0;
    for (auto shift = 0; shift < sectors; ++shift) {
        auto similarity = 0.0f;
        auto valid = 0;
        for (auto column = 0; column < sectors; ++column) {
            const auto matched = (column + shift) % sectors;
            if (query_norms(column) == 0.0f || candidate_norms(matched) == 0.0f) {
                continue;
            }
            similarity += query.col(column).dot(candidate.col(matched))
                        / (query_norms(column) * candidate_norms(matched));
            ++valid;
        }

        const auto distance = valid > 0 ? 1.0f - similarity / static_cast<float>(valid) : 1.0f;
        if (distance < best_distance) {
            best_distance = distance;
            best_shift = shift;
        }
    }
    return {best_distance, best_shift};
}

} // namespace rmcs
