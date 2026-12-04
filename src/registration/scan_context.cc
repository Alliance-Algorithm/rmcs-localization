#include "registration/scan_context.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

namespace rmcs {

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

auto ScanContext::compare(
    const Descriptor& query, const Descriptor& candidate, int min_valid_columns)
    -> std::pair<float, int> {
    const auto sectors = static_cast<int>(query.cols());
    if (sectors == 0 || query.rows() != candidate.rows() || query.cols() != candidate.cols()) {
        return {1.0f, 0};
    }

    const Eigen::VectorXf query_norms = query.colwise().norm();
    const Eigen::VectorXf candidate_norms = candidate.colwise().norm();
    const int query_nonzero = static_cast<int>((query_norms.array() > 0.0f).count());
    const int candidate_nonzero = static_cast<int>((candidate_norms.array() > 0.0f).count());
    const int required_valid = std::max(1, std::min(min_valid_columns, sectors));
    if (query_nonzero < required_valid || candidate_nonzero < required_valid) {
        return {1.0f, 0};
    }

    auto best_distance = 1.0f;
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

        if (valid < required_valid) {
            continue;
        }
        const auto distance = 1.0f - similarity / static_cast<float>(valid);
        if (distance < best_distance) {
            best_distance = distance;
            best_shift = shift;
        }
    }
    return {best_distance, best_shift};
}

} // namespace rmcs
