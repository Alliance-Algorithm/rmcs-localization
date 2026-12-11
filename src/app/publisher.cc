#include "app/publisher.hh"
#include "common/lie.hh"
#include "util/convert.hh"
#include "util/logger.hh"

#include <pcl_conversions/pcl_conversions.h>

#include <fcntl.h>
#include <unistd.h>

#include <geometry_msgs/msg/transform_stamped.hpp>

#include <tuple>

namespace rmcs::app {

namespace {

using log = util::Log<[] { return "rmcs_localization"; }>;

constexpr auto kRelocalizeResultFifo = "/tmp/rmcs-navigation/relocalize/result";

auto to_status(HealthStatus status) -> std::uint8_t {
    using Msg = rmcs_localization::msg::LocalizationState;
    switch (status) {
        case HealthStatus::WAITING:
            return Msg::WAITING;
        case HealthStatus::NORMAL:
            return Msg::NORMAL;
        case HealthStatus::OBS_DEGRADED:
            return Msg::OBS_DEGRADED;
        case HealthStatus::SUSPECT:
            return Msg::SUSPECT;
        case HealthStatus::LOST:
            return Msg::LOST;
    }
    return Msg::LOST;
}

// 除时间戳外的内容是否一致，一致时只按心跳周期重发
auto same_content(
    const rmcs_localization::msg::LocalizationState& lhs,
    const rmcs_localization::msg::LocalizationState& rhs) -> bool {
    return lhs.status == rhs.status && lhs.phase == rhs.phase && lhs.mode == rhs.mode
        && lhs.localized == rhs.localized && lhs.generation == rhs.generation
        && lhs.consecutive_conflicts == rhs.consecutive_conflicts && lhs.reason == rhs.reason
        && lhs.last_relocalization == rhs.last_relocalization;
}

} // namespace

Publisher::Publisher(rclcpp::Node& node, const NodeConfig& config)
    : node{node}
    , config_{config} {
    tf_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(node);

    pose_publisher = node.create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "~/localization_pose", 10);
    state_publisher = node.create_publisher<rmcs_localization::msg::LocalizationState>(
        "~/localization_state", rclcpp::QoS{1}.reliable().transient_local());

    if (config_.debug.publish_registration_clouds) {
        origin_cloud_publisher =
            node.create_publisher<sensor_msgs::msg::PointCloud2>("~/origin_pointcloud", 10);
        mapped_cloud_publisher =
            node.create_publisher<sensor_msgs::msg::PointCloud2>("~/mapped_pointcloud", 10);
        debug_timer = node.create_wall_timer(
            std::chrono::duration<double>{config_.debug.period}, [this] { publish_debug_clouds(); });
    }
}

auto Publisher::publish_transform(const Eigen::Isometry3f& world_from_odom) -> void {
    // 时间戳前推一小段：下游按最新传感器时间查询 world -> odom 时无需等待下一次发布
    auto msg = geometry_msgs::msg::TransformStamped{};
    msg.header.stamp =
        node.now() + rclcpp::Duration::from_seconds(config_.output_stamp_offset);
    msg.header.frame_id = config_.world_frame;
    msg.child_frame_id = config_.odom_frame;
    util::convert_orientation(Eigen::Quaternionf{world_from_odom.rotation()}, msg.transform.rotation);
    util::convert_translation(
        Eigen::Translation3f{world_from_odom.translation()}, msg.transform.translation);
    tf_broadcaster->sendTransform(msg);
}

auto Publisher::publish_pose(
    double stamp, const Eigen::Isometry3f& world_from_odom, const Eigen::Isometry3f& odom_from_base,
    const std::optional<Matrix6>& covariance) -> void {
    const auto world_from_base = Eigen::Isometry3f{world_from_odom * odom_from_base};

    auto msg = geometry_msgs::msg::PoseWithCovarianceStamped{};
    msg.header.stamp = rclcpp::Time{static_cast<std::int64_t>(stamp * 1e9), RCL_ROS_TIME};
    msg.header.frame_id = config_.world_frame;
    util::convert_translation(
        Eigen::Translation3f{world_from_base.translation()}, msg.pose.pose.position);
    util::convert_orientation(
        Eigen::Quaternionf{world_from_base.rotation()}, msg.pose.pose.orientation);

    if (covariance) {
        // world_from_odom * Exp(d) * odom_from_base = world_from_base * Exp(Ad(base_from_odom) * d)
        // 再把机体系右乘扰动旋到 world 系，得到 ROS 约定的位置误差 / 世界系旋转误差
        const auto base_from_odom = Eigen::Isometry3d{odom_from_base.inverse().matrix().cast<double>()};
        const auto rotation = Eigen::Matrix3d{world_from_base.rotation().cast<double>()};
        auto to_world = Matrix6{Matrix6::Zero()};
        to_world.topLeftCorner<3, 3>() = rotation;
        to_world.bottomRightCorner<3, 3>() = rotation;
        const auto jacobian = Matrix6{to_world * lie::adjoint(base_from_odom)};
        const auto rt = Matrix6{jacobian * *covariance * jacobian.transpose()};

        // [rx, ry, rz, tx, ty, tz] -> ROS 的 [x, y, z, rx, ry, rz]
        auto ros = Matrix6{};
        ros.topLeftCorner<3, 3>() = rt.bottomRightCorner<3, 3>();
        ros.topRightCorner<3, 3>() = rt.bottomLeftCorner<3, 3>();
        ros.bottomLeftCorner<3, 3>() = rt.topRightCorner<3, 3>();
        ros.bottomRightCorner<3, 3>() = rt.topLeftCorner<3, 3>();
        for (int row = 0; row < 6; ++row) {
            for (int col = 0; col < 6; ++col) {
                msg.pose.covariance[static_cast<std::size_t>(row * 6 + col)] = ros(row, col);
            }
        }
    }
    pose_publisher->publish(msg);
}

auto Publisher::publish_state(const State& state) -> void {
    auto msg = rmcs_localization::msg::LocalizationState{};
    msg.header.stamp = node.now();
    msg.header.frame_id = config_.world_frame;
    msg.status = to_status(state.health.status);
    msg.status_name = HealthStateMachine::status_name(state.health.status);
    msg.phase = state.phase;
    msg.mode = state.mode;
    msg.localized = state.localized;
    msg.pose_trusted = HealthStateMachine::pose_trusted(state.health.status);
    msg.tf_frozen = HealthStateMachine::tf_frozen(state.health.status);
    msg.generation = state.health.generation;
    msg.consecutive_conflicts = state.health.consecutive_conflicts;
    msg.reason = state.health.reason;
    msg.last_relocalization = last_relocalization;

    const auto now = std::chrono::steady_clock::now();
    const auto heartbeat_due =
        now - last_state_time >= std::chrono::duration<double>{config_.state_period};
    if (last_state && same_content(*last_state, msg) && !heartbeat_due) {
        return;
    }
    state_publisher->publish(msg);
    last_state = std::move(msg);
    last_state_time = now;
}

auto Publisher::report_relocalization(const std::string& text) -> void {
    last_relocalization = text;
    // 导航端未启动时 open 失败，仅本地日志
    if (const auto fd = ::open(kRelocalizeResultFifo, O_WRONLY | O_NONBLOCK); fd >= 0) {
        std::ignore = ::write(fd, text.data(), text.size());
        ::close(fd);
    } else {
        log::warn("failed to open relocalize result fifo");
    }
}

auto Publisher::set_origin_cloud(std::shared_ptr<const PointCloud> cloud) -> void {
    if (debug_clouds_enabled()) {
        origin_cloud = std::move(cloud);
    }
}

auto Publisher::set_mapped_cloud(std::shared_ptr<const PointCloud> cloud) -> void {
    if (debug_clouds_enabled()) {
        mapped_cloud = std::move(cloud);
    }
}

auto Publisher::publish_debug_clouds() -> void {
    const auto stamp = node.now();
    if (origin_cloud && !origin_cloud->empty()) {
        publish_cloud(origin_cloud_publisher, *origin_cloud, stamp);
    }
    if (mapped_cloud && !mapped_cloud->empty()) {
        publish_cloud(mapped_cloud_publisher, *mapped_cloud, stamp);
    }
}

auto Publisher::publish_cloud(
    const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& publisher,
    const PointCloud& cloud, const rclcpp::Time& stamp) const -> void {
    if (publisher->get_subscription_count() == 0) {
        return;
    }
    auto msg = sensor_msgs::msg::PointCloud2{};
    pcl::toROSMsg(cloud, msg);
    msg.header.stamp = stamp;
    msg.header.frame_id = config_.world_frame;
    publisher->publish(msg);
}

} // namespace rmcs::app
