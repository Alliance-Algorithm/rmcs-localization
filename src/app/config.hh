#pragma once

#include "localization/drift_filter.hh"
#include "localization/global_relocalizer.hh"
#include "localization/relocalizer.hh"
#include "localization/tracker.hh"
#include "mapping/keyframe_graph.hh"
#include "odometry/divergence_monitor.hh"
#include "output/transform_smoother.hh"

#include <Eigen/Geometry>
#include <rclcpp/node.hpp>

#include <string>
#include <string_view>

namespace rmcs::app {

// 节点完整配置：集中从 ROS 参数服务器读取，算法模块只接收对应的纯 C++ Config 结构体
struct NodeConfig {
    std::string world_frame;
    std::string odom_frame;
    std::string base_frame;

    std::string pointcloud_topic;
    std::string odometry_topic;
    std::string reset_service;
    bool use_prior_map{};
    std::string map_path;

    double collect_duration{};
    int max_recovery_failures{};
    double tracking_period{};
    double tracking_window{};
    int max_tracking_failures{};
    double keyframe_window{};
    int max_loop_relocalization_attempts{};

    double output_period{};
    double output_stamp_offset{};

    Eigen::Isometry3f initial_world_from_odom_red{Eigen::Isometry3f::Identity()};
    Eigen::Isometry3f initial_world_from_odom_blue{Eigen::Isometry3f::Identity()};

    Relocalizer::Config relocalizer;
    GlobalRelocalizer::Config global_relocalizer;
    Tracker::Config tracker;
    DriftFilter::Config drift_filter;
    KeyframeGraph::Config keyframe_graph;
    DivergenceMonitor::Config divergence_monitor;
    TransformSmoother::Config smoother;

    auto initial_world_to_odom(std::string_view mode) const -> const Eigen::Isometry3f& {
        return mode == "red" ? initial_world_from_odom_red : initial_world_from_odom_blue;
    }
};

auto load_node_config(rclcpp::Node& node) -> NodeConfig;

} // namespace rmcs::app
