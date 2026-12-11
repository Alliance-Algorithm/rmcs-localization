#pragma once

#include "localization/prior_map.hh"
#include "localization/relocalizer.hh"
#include "mapping/map_bundle.hh"
#include "registration/scan_context.hh"

#include <Eigen/Geometry>

#include <expected>
#include <optional>
#include <string>
#include <vector>

namespace rmcs {

// 全局重定位：前端重置后 odom 原点在 world 中未知，用 Scan Context 检索候选位置与 yaw，再逐个精配准验证
// 若先验地图包目录中存在匹配的 scan_context.bin 则直接加载，否则在启动时按网格生成
class GlobalRelocalizer {
public:
    using PointCloud = Registration::PointCloud;

    struct Bounds2D {
        float x_min{};
        float x_max{};
        float y_min{};
        float y_max{};
    };

    struct Config {
        ScanContext::Config descriptor{};
        float grid_resolution{1.0f};
        float hint_radius{8.0f};
        std::size_t candidates{10};
    };

    // 从点云按网格筛选可站立地面格并生成 Scan Context 描述子（在线启动与离线建包共用）
    static auto build_entries(
        const PointCloud& map_cloud, const ScanContext::Config& descriptor_config,
        float grid_resolution, std::optional<Bounds2D> bounds = std::nullopt)
        -> std::vector<DescriptorEntry>;

    auto initialize(const Config& config, const PriorMap& map) -> void;

    auto size() const -> std::size_t { return entries.size(); }
    auto loaded_from_bundle() const -> bool { return loaded_from_bundle_; }

    // scan 位于 odom 系；hint 为最后可信的 world 系位置，只在其 hint_radius 内检索，排除场地对称一侧的候选
    // 成功时返回 world -> odom
    auto relocalize(
        Relocalizer& relocalizer, const PriorMap& map, const PointCloud& scan,
        const Eigen::Vector3f& odom_position, const Eigen::Vector3f& hint)
        -> std::expected<Registration::Result, std::string>;

private:
    struct Candidate {
        const DescriptorEntry* entry;
        float distance;
        float yaw;
    };

    auto search(const ScanContext::Descriptor& query, const Eigen::Vector3f& hint) const
        -> std::vector<Candidate>;

    Config config_{};
    bool loaded_from_bundle_{false};
    std::vector<DescriptorEntry> entries;
};

} // namespace rmcs
