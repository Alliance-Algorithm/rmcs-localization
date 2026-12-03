#pragma once

#include "util/pimpl.hh"

#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <string>

namespace rmcs {

// 配准引擎：预处理（体素 + 离群点）+ ICP/GICP 配准
// ICP 使用 small_gicp 核心实现（多线程），GICP/VGICP 使用其 PCL 封装
class Registration {
    RMCS_PIMPL_DEFINTION(Registration)

public:
    using PointCloud = pcl::PointCloud<pcl::PointXYZ>;
    using Hessian = Eigen::Matrix<double, 6, 6>;

    struct Config {
        std::string type{"ICP"};
        double distance_threshold{1.0};
        int threads{4};
        float voxel_lx{0.1f};
        float voxel_ly{0.1f};
        float voxel_lz{0.1f};
        int outlier_mean_k{20};
        double outlier_stddev_mul_thresh{1.0};
    };

    struct Result {
        Eigen::Isometry3f transformation;
        double fitness;      // 与 PCL 同语义：内点均方距离
        std::size_t points;  // 预处理后的 scan 点数
        std::size_t inliers;
        double error;        // 优化目标 0.5 * sum(e^T * W * e)，ICP 的 W 为单位阵，GICP 为点协方差之逆
        Hessian hessian;     // 顺序 [rx, ry, rz, tx, ty, tz]，定义在右乘扰动 T * Exp(d) 上
    };

    auto initialize(const Config& config) -> void;

    // 输入点云拷贝后再预处理，不修改调用方数据
    auto register_map(const PointCloud& map) -> void;
    auto register_scan(const PointCloud& scan) -> void;

    auto match(const Eigen::Isometry3f& guess, int iterations) -> Result;
};

} // namespace rmcs
