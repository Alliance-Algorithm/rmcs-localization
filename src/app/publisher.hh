#pragma once

#include "app/config.hh"
#include "localization/state_machine.hh"

#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rmcs_localization/msg/localization_state.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

namespace rmcs::app {

// 节点对外输出：
// - TF world -> odom
// - ~/localization_pose：world 系下的 base 位姿（geometry_msgs/PoseWithCovarianceStamped）
// - ~/localization_state：健康态 + 可信标记 + 代次，变化时立即发布，否则按心跳周期重发
// - ~/origin_pointcloud / ~/mapped_pointcloud：配准调试点云，受 debug.publish_registration_clouds 控制
// - FIFO /tmp/rmcs-navigation/relocalize/result：重定位结果回传导航端
class Publisher {
public:
    using PointCloud = pcl::PointCloud<pcl::PointXYZ>;
    using Matrix6 = Eigen::Matrix<double, 6, 6>;

    struct State {
        HealthSnapshot health;
        std::string phase;
        std::string mode;
        bool localized{};
    };

    Publisher(rclcpp::Node& node, const NodeConfig& config);

    auto publish_transform(const Eigen::Isometry3f& world_from_odom) -> void;

    // covariance 定义在 world_from_odom 的右乘扰动上，顺序 [rx, ry, rz, tx, ty, tz]；为空时不填协方差
    auto publish_pose(
        double stamp, const Eigen::Isometry3f& world_from_odom,
        const Eigen::Isometry3f& odom_from_base, const std::optional<Matrix6>& covariance) -> void;

    auto publish_state(const State& state) -> void;

    // 写入 FIFO 并记录到 ~/localization_state 的 last_relocalization
    auto report_relocalization(const std::string& text) -> void;

    auto debug_clouds_enabled() const -> bool { return config_.debug.publish_registration_clouds; }
    auto set_origin_cloud(std::shared_ptr<const PointCloud> cloud) -> void;
    auto set_mapped_cloud(std::shared_ptr<const PointCloud> cloud) -> void;

private:
    auto publish_debug_clouds() -> void;
    auto publish_cloud(
        const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& publisher,
        const PointCloud& cloud, const rclcpp::Time& stamp) const -> void;

    rclcpp::Node& node;
    const NodeConfig& config_;

    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_publisher;
    rclcpp::Publisher<rmcs_localization::msg::LocalizationState>::SharedPtr state_publisher;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr origin_cloud_publisher;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr mapped_cloud_publisher;
    rclcpp::TimerBase::SharedPtr debug_timer;

    std::shared_ptr<const PointCloud> origin_cloud;
    std::shared_ptr<const PointCloud> mapped_cloud;

    std::string last_relocalization;
    std::optional<rmcs_localization::msg::LocalizationState> last_state;
    std::chrono::steady_clock::time_point last_state_time{};
};

} // namespace rmcs::app
