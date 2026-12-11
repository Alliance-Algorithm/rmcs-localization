#include "app/frontend_adapter.hh"
#include "util/logger.hh"

#include <pcl/common/transforms.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2/exceptions.h>
#include <tf2_eigen/tf2_eigen.hpp>

#include <algorithm>
#include <chrono>
#include <format>

namespace rmcs::app {

namespace {

using log = util::Log<[] { return "rmcs_localization"; }>;

// 里程计插值缓存时长与允许的外推量
constexpr auto kOdometryHistory = 10.0;    // s
constexpr auto kOdometryExtrapolation = 0.05; // s

auto to_tf2_time(double stamp) -> tf2::TimePoint {
    return tf2::TimePoint{
        std::chrono::duration_cast<tf2::Duration>(std::chrono::duration<double>{stamp})};
}

auto pose_source_name(FrontendConfig::PoseSource source) -> const char* {
    return source == FrontendConfig::PoseSource::TF ? "tf" : "odometry";
}

} // namespace

FrontendAdapter::FrontendAdapter(
    rclcpp::Node& node, const FrontendConfig& config, std::string odom_frame,
    std::string base_frame, PointCloudHandler on_pointcloud, OdometryHandler on_odometry)
    : config_{config}
    , odom_frame{std::move(odom_frame)}
    , base_frame{std::move(base_frame)}
    , on_pointcloud{std::move(on_pointcloud)}
    , on_odometry{std::move(on_odometry)} {
    tf_buffer = std::make_unique<tf2_ros::Buffer>(node.get_clock());
    tf_listener = std::make_unique<tf2_ros::TransformListener>(*tf_buffer);

    pointcloud_subscription = node.create_subscription<sensor_msgs::msg::PointCloud2>(
        config_.pointcloud_topic, rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg) {
            handle_pointcloud(msg);
        });

    if (!config_.odometry_topic.empty()) {
        odometry_subscription = node.create_subscription<nav_msgs::msg::Odometry>(
            config_.odometry_topic, rclcpp::SensorDataQoS(),
            [this](const nav_msgs::msg::Odometry::ConstSharedPtr& msg) { handle_odometry(msg); });
    }
}

auto FrontendAdapter::handle_pointcloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg)
    -> void {
    const auto stamp = rclcpp::Time{msg->header.stamp}.seconds();
    latest_pointcloud_stamp = std::max(latest_pointcloud_stamp, stamp);
    if (stamp <= discard_before) {
        return;
    }

    auto cloud = std::make_shared<PointCloud>();
    pcl::fromROSMsg(*msg, *cloud);

    // 点云不在 odom 系时（如机体系点云）转换到 odom 系
    const auto& frame = msg->header.frame_id;
    if (!frame.empty() && frame != odom_frame) {
        const auto odom_from_cloud =
            (config_.pose_source == FrontendConfig::PoseSource::ODOMETRY && frame == base_frame)
                ? interpolate_odometry(stamp)
                : lookup_tf(odom_frame, frame, stamp - 1e-3);
        if (!odom_from_cloud) {
            return;
        }
        auto transformed = std::make_shared<PointCloud>();
        pcl::transformPointCloud(*cloud, *transformed, odom_from_cloud->matrix());
        cloud = std::move(transformed);
    }
    on_pointcloud(stamp, std::move(cloud));
}

auto FrontendAdapter::handle_odometry(const nav_msgs::msg::Odometry::ConstSharedPtr& msg) -> void {
    const auto stamp = rclcpp::Time{msg->header.stamp}.seconds();
    if (stamp <= discard_before) {
        return;
    }
    const auto& position = msg->pose.pose.position;
    const auto& orientation = msg->pose.pose.orientation;

    if (config_.pose_source == FrontendConfig::PoseSource::ODOMETRY) {
        if (odometry_poses.empty() || stamp > odometry_poses.back().stamp) {
            const auto pose = Eigen::Isometry3f{
                Eigen::Translation3f{
                    static_cast<float>(position.x), static_cast<float>(position.y),
                    static_cast<float>(position.z)}
                * Eigen::Quaternionf{
                    static_cast<float>(orientation.w), static_cast<float>(orientation.x),
                    static_cast<float>(orientation.y), static_cast<float>(orientation.z)}
                      .normalized()};
            odometry_poses.push_back({stamp, pose});
            while (odometry_poses.size() > 2
                   && odometry_poses.front().stamp < stamp - kOdometryHistory) {
                odometry_poses.pop_front();
            }
        }
    }
    on_odometry(stamp, Eigen::Vector3d{position.x, position.y, position.z});
}

auto FrontendAdapter::lookup_odom_from_base(double stamp) const
    -> std::optional<Eigen::Isometry3f> {
    if (config_.pose_source == FrontendConfig::PoseSource::ODOMETRY) {
        auto pose = interpolate_odometry(stamp);
        if (!pose) {
            log::warn("no odometry sample around stamp %.3f", stamp);
        }
        return pose;
    }
    // 浮点转纳秒会略晚于真实时间戳，与最新数据恰好相等时 tf2 判为向未来外推
    return lookup_tf(odom_frame, base_frame, stamp - 1e-3);
}

auto FrontendAdapter::lookup_latest_odom_from_base() const
    -> std::optional<std::pair<double, Eigen::Isometry3f>> {
    if (config_.pose_source == FrontendConfig::PoseSource::ODOMETRY) {
        if (odometry_poses.empty()) {
            return std::nullopt;
        }
        return std::pair{odometry_poses.back().stamp, odometry_poses.back().odom_from_base};
    }
    try {
        const auto transform =
            tf_buffer->lookupTransform(odom_frame, base_frame, tf2::TimePointZero);
        return std::pair{
            rclcpp::Time{transform.header.stamp}.seconds(),
            Eigen::Isometry3f{tf2::transformToEigen(transform).matrix().cast<float>()}};
    } catch (const tf2::TransformException&) {
        return std::nullopt;
    }
}

auto FrontendAdapter::isolate() -> void {
    discard_before = latest_pointcloud_stamp;
    odometry_poses.clear();
    tf_buffer->clear();
}

auto FrontendAdapter::describe() const -> std::string {
    return std::format(
        "frontend={} (pointcloud={}, odometry={}, pose_source={}, reset_service={})", config_.type,
        config_.pointcloud_topic, config_.odometry_topic.empty() ? "<none>" : config_.odometry_topic,
        pose_source_name(config_.pose_source),
        config_.reset_service.empty() ? "<none>" : config_.reset_service);
}

auto FrontendAdapter::lookup_tf(
    const std::string& target, const std::string& source, double stamp) const
    -> std::optional<Eigen::Isometry3f> {
    try {
        const auto transform = tf_buffer->lookupTransform(target, source, to_tf2_time(stamp));
        return Eigen::Isometry3f{tf2::transformToEigen(transform).matrix().cast<float>()};
    } catch (const tf2::TransformException& e) {
        log::warn("failed to lookup %s -> %s: %s", target.c_str(), source.c_str(), e.what());
        return std::nullopt;
    }
}

auto FrontendAdapter::interpolate_odometry(double stamp) const -> std::optional<Eigen::Isometry3f> {
    if (odometry_poses.empty() || stamp < odometry_poses.front().stamp
        || stamp > odometry_poses.back().stamp + kOdometryExtrapolation) {
        return std::nullopt;
    }
    if (stamp >= odometry_poses.back().stamp) {
        return odometry_poses.back().odom_from_base;
    }

    const auto upper = std::ranges::lower_bound(odometry_poses, stamp, {}, &PoseSample::stamp);
    if (upper->stamp == stamp || upper == odometry_poses.begin()) {
        return upper->odom_from_base;
    }
    const auto& after = *upper;
    const auto& before = *std::prev(upper);
    const auto ratio = static_cast<float>((stamp - before.stamp) / (after.stamp - before.stamp));

    const auto translation = Eigen::Vector3f{
        before.odom_from_base.translation()
        + ratio * (after.odom_from_base.translation() - before.odom_from_base.translation())};
    const auto rotation = Eigen::Quaternionf{before.odom_from_base.rotation()}.slerp(
        ratio, Eigen::Quaternionf{after.odom_from_base.rotation()});
    return Eigen::Isometry3f{Eigen::Translation3f{translation} * rotation};
}

} // namespace rmcs::app
