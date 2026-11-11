#pragma once

#include <Eigen/Core>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <rclcpp/node.hpp>

#include <utility>

namespace rmcs {

// Scan Context：以原点为中心按半径（环）与方位（扇区）划分点云，每格记录相对地面的最大高度
// 点云需已与重力对齐，原点取在地面高度上；只统计 [min_height, max_height] 内的点，排除地面与棚顶
class ScanContext {
public:
    using PointCloud = pcl::PointCloud<pcl::PointXYZ>;
    using Descriptor = Eigen::MatrixXf; // rings x sectors，空格为 0

    struct Config {
        int rings;
        int sectors;
        float max_radius;
        float min_height;
        float max_height;
        float base_height; // base_link 原点离地高度，机器人处生成描述子时用于确定地面原点
    };

    static auto read_config(rclcpp::Node& node) -> Config;

    static auto make(const PointCloud& cloud, const Eigen::Vector3f& origin, const Config& config)
        -> Descriptor;

    // 返回 {距离, 扇区偏移}：距离为 1 - 列余弦相似度均值，越小越相似
    // 偏移 s 表示 query 的第 j 列对应 candidate 的第 j + s 列，即 candidate 坐标系相对 query 转过 s 个扇区
    static auto compare(const Descriptor& query, const Descriptor& candidate)
        -> std::pair<float, int>;
};

} // namespace rmcs
