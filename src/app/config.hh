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

// 前端（Point-LIO / ZLIO / 奥丁之眼等）输入约定，由 FrontendAdapter 统一转换
struct FrontendConfig {
    enum class PoseSource {
        TF,       // 查询 odom -> base TF
        ODOMETRY, // 由里程计话题插值，前端不发布 TF 时使用
    };

    std::string type;             // 仅用于日志
    std::string pointcloud_topic; // frame_id 不是 odom 系时按 TF 变换到 odom 系
    std::string odometry_topic;   // nav_msgs/Odometry，留空则关闭发散与断流检测
    PoseSource pose_source{PoseSource::TF};
    std::string reset_service;    // std_srvs/Trigger，留空表示前端不支持重置
    double reset_timeout{3.0};    // s
};

struct DebugConfig {
    bool publish_registration_clouds{};
    double period{1.0}; // s
};

// 节点完整配置：集中从 ROS 参数服务器读取，算法模块只接收对应的纯 C++ Config 结构体
struct NodeConfig {
    std::string world_frame;
    std::string odom_frame;
    std::string base_frame;

    FrontendConfig frontend;
    DebugConfig debug;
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
    double state_period{}; // ~/localization_state 心跳周期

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
