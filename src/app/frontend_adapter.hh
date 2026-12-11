#pragma once

#include "app/config.hh"

#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <rclcpp/rclcpp.hpp>

#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <deque>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>

namespace rmcs::app {

// 前端适配层：把 Point-LIO / ZLIO / 奥丁之眼等前端的输出统一为
// - odom 系点云（frame_id 不是 odom 时按 TF 变换到 odom 系）
// - 任意时刻的 odom -> base 位姿（来自 TF，或由里程计话题插值）
// - 里程计位置序列（供发散与断流检测）
// 所有回调都在 executor 线程中执行
class FrontendAdapter {
public:
    using PointCloud = pcl::PointCloud<pcl::PointXYZ>;
    using PointCloudHandler = std::function<void(double stamp, std::shared_ptr<const PointCloud>)>;
    using OdometryHandler = std::function<void(double stamp, const Eigen::Vector3d& position)>;

    FrontendAdapter(
        rclcpp::Node& node, const FrontendConfig& config, std::string odom_frame,
        std::string base_frame, PointCloudHandler on_pointcloud, OdometryHandler on_odometry);

    auto lookup_odom_from_base(double stamp) const -> std::optional<Eigen::Isometry3f>;

    // 最新可用的 odom -> base 及其时间戳
    auto lookup_latest_odom_from_base() const -> std::optional<std::pair<double, Eigen::Isometry3f>>;

    // 前端重置被接受后调用：重置前已发出的数据属于旧 odom 系，
    // 丢弃不晚于当前最新点云时间戳（与消息同时间基）的点云与位姿，并清空 TF 缓存
    auto isolate() -> void;

    auto describe() const -> std::string;

private:
    struct PoseSample {
        double stamp;
        Eigen::Isometry3f odom_from_base;
    };

    auto handle_pointcloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg) -> void;
    auto handle_odometry(const nav_msgs::msg::Odometry::ConstSharedPtr& msg) -> void;

    auto lookup_tf(const std::string& target, const std::string& source, double stamp) const
        -> std::optional<Eigen::Isometry3f>;
    auto interpolate_odometry(double stamp) const -> std::optional<Eigen::Isometry3f>;

    FrontendConfig config_;
    std::string odom_frame;
    std::string base_frame;
    PointCloudHandler on_pointcloud;
    OdometryHandler on_odometry;

    std::unique_ptr<tf2_ros::Buffer> tf_buffer;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener;

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_subscription;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_subscription;

    std::deque<PoseSample> odometry_poses; // 仅 pose_source == ODOMETRY 时使用
    double latest_pointcloud_stamp = 0.0;
    double discard_before = 0.0;
};

} // namespace rmcs::app
