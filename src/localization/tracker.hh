#pragma once

#include "common/rejection.hh"
#include "localization/prior_map.hh"
#include "registration/registration.hh"

#include <Eigen/Geometry>
#include <rclcpp/node.hpp>

#include <expected>

namespace rmcs {

// 持续地图跟踪：以当前 world -> odom 为初值，将最近一段 odom 系点云配准到先验地图
// 点数不足视为弱观测，内点比例或 fitness 不达标视为冲突，其余观测连同信息矩阵交给漂移滤波
class Tracker {
public:
    using PointCloud = Registration::PointCloud;
    using Information = Eigen::Matrix<double, 6, 6>;

    struct Observation {
        Eigen::Isometry3f world_from_odom;
        Information information; // 定义在 world -> odom 的右乘扰动上，顺序 [rx, ry, rz, tx, ty, tz]
    };

    auto initialize(rclcpp::Node& node, const PriorMap& map) -> void;

    auto track(const PointCloud& scan, const Eigen::Isometry3f& world_from_odom)
        -> std::expected<Observation, Rejection>;

private:
    Registration registration;

    int iterations{};
    std::size_t min_points{};
    double min_inlier_ratio{};
    double max_fitness{};
    double effective_points{};
};

} // namespace rmcs
