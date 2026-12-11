#include "localization/global_relocalizer.hh"

#include <pcl/filters/voxel_grid.h>

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>
#include <numbers>
#include <unordered_map>

namespace rmcs {

namespace {

// 地面之上这一高度段内有点的格子视为障碍（墙、台阶、柱子），机器人无法站在其中
constexpr auto kObstacleMinHeight = 0.2f;
constexpr auto kObstacleMaxHeight = 1.5f;
constexpr auto kMaxObstaclePoints = 3;

struct Cell {
    float ground = std::numeric_limits<float>::max();
    int obstacle_points = 0;
};

} // namespace

auto GlobalRelocalizer::build_entries(
    const PointCloud& map_cloud, const ScanContext::Config& descriptor_config,
    float grid_resolution, std::optional<Bounds2D> bounds) -> std::vector<DescriptorEntry> {
    if (map_cloud.empty() || grid_resolution <= 0.0f) {
        return {};
    }

    auto cloud = PointCloud{};
    auto voxel_grid = pcl::VoxelGrid<pcl::PointXYZ>{};
    voxel_grid.setInputCloud(map_cloud.makeShared());
    voxel_grid.setLeafSize(0.2f, 0.2f, 0.2f);
    voxel_grid.filter(cloud);

    auto key = [&](const pcl::PointXYZ& point) {
        return std::pair{
            static_cast<int>(std::floor(point.x / grid_resolution)),
            static_cast<int>(std::floor(point.y / grid_resolution))};
    };
    auto hash = [](const std::pair<int, int>& k) {
        return std::hash<long long>{}((static_cast<long long>(k.first) << 32) ^ k.second);
    };
    auto cells = std::unordered_map<std::pair<int, int>, Cell, decltype(hash)>{0, hash};

    for (const auto& point : cloud) {
        auto& cell = cells[key(point)];
        cell.ground = std::min(cell.ground, point.z);
    }
    for (const auto& point : cloud) {
        auto& cell = cells[key(point)];
        const auto height = point.z - cell.ground;
        if (height > kObstacleMinHeight && height < kObstacleMaxHeight) {
            ++cell.obstacle_points;
        }
    }

    std::vector<DescriptorEntry> result;
    for (const auto& [index, cell] : cells) {
        if (cell.obstacle_points >= kMaxObstaclePoints) {
            continue;
        }
        const float cx = (static_cast<float>(index.first) + 0.5f) * grid_resolution;
        const float cy = (static_cast<float>(index.second) + 0.5f) * grid_resolution;
        if (bounds
            && (cx < bounds->x_min || cx > bounds->x_max || cy < bounds->y_min
                || cy > bounds->y_max)) {
            continue;
        }
        const auto origin = Eigen::Vector3f{cx, cy, cell.ground};
        result.push_back({origin, ScanContext::make(cloud, origin, descriptor_config)});
    }
    return result;
}

auto GlobalRelocalizer::initialize(const Config& config, const PriorMap& map) -> void {
    config_ = config;
    loaded_from_bundle_ = false;

    if (const auto& dir = map.bundle_dir()) {
        if (auto loaded = load_descriptor_bank(*dir / "scan_context.bin", config_.descriptor)) {
            entries = std::move(*loaded);
            loaded_from_bundle_ = true;
            return;
        }
    }

    entries = build_entries(map.cloud(), config_.descriptor, config_.grid_resolution);
}

auto GlobalRelocalizer::search(
    const ScanContext::Descriptor& query, const Eigen::Vector3f& hint) const
    -> std::vector<Candidate> {
    const auto sector_angle =
        2.0f * std::numbers::pi_v<float> / static_cast<float>(config_.descriptor.sectors);

    auto result = std::vector<Candidate>{};
    for (const auto& entry : entries) {
        if ((entry.origin.head<2>() - hint.head<2>()).norm() > config_.hint_radius) {
            continue;
        }
        const auto [distance, shift] = ScanContext::compare(query, entry.descriptor);
        result.push_back({&entry, distance, static_cast<float>(shift) * sector_angle});
    }

    const auto count = std::min(config_.candidates, result.size());
    std::ranges::partial_sort(
        result, result.begin() + static_cast<std::ptrdiff_t>(count), {}, &Candidate::distance);
    result.resize(count);
    return result;
}

auto GlobalRelocalizer::relocalize(
    Relocalizer& relocalizer, const PriorMap& map, const PointCloud& scan,
    const Eigen::Vector3f& odom_position, const Eigen::Vector3f& hint)
    -> std::expected<Registration::Result, std::string> {
    const auto odom_ground =
        Eigen::Vector3f{odom_position - config_.descriptor.base_height * Eigen::Vector3f::UnitZ()};
    const auto query = ScanContext::make(scan, odom_ground, config_.descriptor);
    const auto found = search(query, hint);
    if (found.empty()) {
        return std::unexpected{
            std::format("no descriptor within {:.1f} m of hint", config_.hint_radius)};
    }

    // 候选的 world 系原点与 odom 系的 odom_ground 重合，两系之间只差一个绕 z 的 yaw
    // 对称场地上描述子最相似的未必是正确位置，因此验证全部候选后取 fitness 最优者
    auto best = std::expected<Registration::Result, std::string>{
        std::unexpected{std::string{"no candidate passed registration"}}};
    for (const auto& candidate : found) {
        const auto guess = Eigen::Isometry3f{
            Eigen::Translation3f{candidate.entry->origin}
            * Eigen::AngleAxisf{candidate.yaw, Eigen::Vector3f::UnitZ()}
            * Eigen::Translation3f{Eigen::Vector3f{-odom_ground}}};
        auto result = relocalizer.refine(map, scan, guess, odom_position);
        if (result && (!best || result->fitness < best->fitness)) {
            best = std::move(result);
        }
    }
    return best;
}

} // namespace rmcs
