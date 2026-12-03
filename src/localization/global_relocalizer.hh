#pragma once

#include "localization/prior_map.hh"
#include "localization/relocalizer.hh"
#include "registration/scan_context.hh"

#include <Eigen/Geometry>

#include <expected>
#include <string>
#include <vector>

namespace rmcs {

// 全局重定位：前端重置后 odom 原点在 world 中未知，用 Scan Context 检索候选位置与 yaw，再逐个精配准验证
// 描述子库在启动时由先验地图按网格生成，只保留机器人能站立的地面格
class GlobalRelocalizer {
public:
    using PointCloud = Registration::PointCloud;

    struct Config {
        ScanContext::Config descriptor{};
        float grid_resolution{1.0f};
        float hint_radius{8.0f};
        std::size_t candidates{10};
    };

    auto initialize(const Config& config, const PriorMap& map) -> void;

    auto size() const -> std::size_t { return entries.size(); }

    // scan 位于 odom 系；hint 为最后可信的 world 系位置，只在其 hint_radius 内检索，排除场地对称一侧的候选
    // 成功时返回 world -> odom
    auto relocalize(
        Relocalizer& relocalizer, const PriorMap& map, const PointCloud& scan,
        const Eigen::Vector3f& odom_position, const Eigen::Vector3f& hint)
        -> std::expected<Registration::Result, std::string>;

private:
    struct Entry {
        Eigen::Vector3f origin; // 地面高度上的网格中心
        ScanContext::Descriptor descriptor;
    };

    struct Candidate {
        const Entry* entry;
        float distance;
        float yaw;
    };

    auto search(const ScanContext::Descriptor& query, const Eigen::Vector3f& hint) const
        -> std::vector<Candidate>;

    ScanContext::Config descriptor_config{};
    float hint_radius{};
    std::size_t candidates{};
    std::vector<Entry> entries;
};

} // namespace rmcs
