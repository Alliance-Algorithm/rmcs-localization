#pragma once

// 离线动态残影清理核心（移植自 z-localization，算法思想源自 FreeDOM, Copyright (c) 2025 Chen Li）
#include "mapping/map_bundle.hh"

#include <Eigen/Core>

#include <cstddef>
#include <functional>
#include <vector>

namespace rmcs::tools::cleanup {

struct Config {
    double voxel_resolution{0.2};       // 自由空间体素边长 (m)
    double raycast_range{20.0};         // 射线自由证据统计上限 (m)
    int free_observations{3};           // 确认为自由空间所需的最少穿越帧数
    int threads{4};                     // OpenMP 并行线程数
    Eigen::Vector3d lidar_origin{Eigen::Vector3d::Zero()}; // 雷达光心在关键帧点云系中的坐标
};

struct Statistics {
    std::size_t input_frames{0};
    std::size_t output_frames{0};
    std::size_t input_points{0};
    std::size_t removed_points{0};
    std::size_t unclassified_points{0};
    double elapsed_seconds{0.0};
};

struct Result {
    std::vector<BundleKeyframe> frames;
    Statistics statistics;
};

using ProgressCallback = std::function<void(const char* phase, std::size_t done, std::size_t total)>;

auto validate_config(const Config& config) -> void;

// 对完整关键帧序列建立自由/占据可见性地图，过滤动态残影点，保留静态与未观测点
auto clean_frames(
    const std::vector<BundleKeyframe>& frames, const Config& config,
    const ProgressCallback& progress = {}) -> Result;

} // namespace rmcs::tools::cleanup
