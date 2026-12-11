#pragma once

#include "registration/scan_context.hh"

#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <cstddef>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace rmcs {

// 与 z-localization 兼容的关键帧地图包格式：
//   <dir>/keyframes.txt     (# backend_map 1, 行格式: index timestamp tx ty tz qx qy qz qw)
//   <dir>/clouds/000000.pcd (关键帧局部点云)
//   <dir>/map.pcd           (融合后的全局先验点云)
//   <dir>/scan_context.bin  (可选，离线预生成的 Scan Context 描述子库)
struct BundleKeyframe {
    int index{0};
    double timestamp{0.0};
    Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};
    std::shared_ptr<pcl::PointCloud<pcl::PointXYZ>> cloud;
};

struct DescriptorEntry {
    Eigen::Vector3f origin{Eigen::Vector3f::Zero()}; // 地面高度上的网格中心
    ScanContext::Descriptor descriptor;
};

// 写出融合全局地图 map.pcd（voxel <= 0 时不做体素降采样）
auto save_fused_map_pcd(
    const std::filesystem::path& path, const std::vector<BundleKeyframe>& frames, double voxel)
    -> void;

// 写出完整关键帧地图包（keyframes.txt + clouds/*.pcd + 可选 map.pcd）
auto save_keyframe_bundle(
    const std::filesystem::path& directory, const std::vector<BundleKeyframe>& frames,
    double map_voxel = 0.15) -> void;

// 读取关键帧地图包（keyframes.txt + clouds/*.pcd）
auto load_keyframe_bundle(const std::filesystem::path& directory) -> std::vector<BundleKeyframe>;

// 写出离线 Scan Context 描述子库（scan_context.bin）
auto save_descriptor_bank(
    const std::filesystem::path& path, const ScanContext::Config& config,
    const std::vector<DescriptorEntry>& entries) -> void;

// 读取离线 Scan Context 描述子库；文件不存在、损坏或几何配置不匹配时返回 nullopt
auto load_descriptor_bank(
    const std::filesystem::path& path, const ScanContext::Config& expected_config)
    -> std::optional<std::vector<DescriptorEntry>>;

} // namespace rmcs
