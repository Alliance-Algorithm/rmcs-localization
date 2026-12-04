#include "app/config.hh"
#include "common/lie.hh"
#include "localization/drift_filter.hh"
#include "localization/global_relocalizer.hh"
#include "localization/prior_map.hh"
#include "localization/relocalizer.hh"
#include "localization/state_machine.hh"
#include "localization/tracker.hh"
#include "mapping/keyframe_graph.hh"
#include "odometry/divergence_monitor.hh"
#include "odometry/scan_window.hh"
#include "output/transform_smoother.hh"
#include "util/convert.hh"
#include "util/fsm.hh"
#include "util/logger.hh"
#include "util/parameter.hh"
#include "util/service.hh"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fcntl.h>
#include <format>
#include <future>
#include <memory>
#include <numbers>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <unistd.h>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl/common/transforms.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/exceptions.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

namespace rmcs {

// 定位节点：只负责接线与调度，算法细节位于各模块
// - Relocalizer：开局触发 / 跟踪丢失时，在初值附近重定位
// - GlobalRelocalizer：前端重置后，用 Scan Context 检索候选再重定位
// - Tracker：周期性配准先验地图并做质量门控
// - DriftFilter：估计 world -> odom 的漂移，融合配准观测
// - KeyframeGraph：无先验地图时的关键帧位姿图与回环
// - DivergenceMonitor：检测 Point-LIO 发散
// - TransformSmoother：限速输出 world -> odom
// 配准在工作线程中执行，结果回到 executor 线程处理，避免阻塞 TF 输出
struct LocalizationNode : rclcpp::Node {
    using PointCloud = Registration::PointCloud;
    using log = util::Log<[] { return "rmcs_localization"; }>;

    // 一次配准任务的输入与结果，输入与代次随结果一起返回，供 executor 线程校验后提交
    template <typename Result>
    struct Job {
        std::uint64_t generation;
        PointCloud scan;
        Eigen::Isometry3f odom_from_base;
        Result result;
    };
    using RelocalizationJob = Job<std::expected<Registration::Result, std::string>>;
    using TrackingJob = Job<std::expected<Tracker::Observation, Rejection>>;
    using MappingJob = Job<std::expected<KeyframeGraph::Update, std::string>>;

    // WAITING：等待开局触发；RESETTING：前端发散或恢复失败，请求 Point-LIO 重置
    // 有先验地图：RELOCALIZING 在初值附近重定位，TRACKING 持续跟踪，GLOBAL_RELOCALIZING 前端重置后全局重定位
    // 无先验地图：MAPPING 建关键帧并检测回环，LOOP_RELOCALIZING 前端重置后通过回环接回原有位姿图
    enum class State {
        WAITING,
        RELOCALIZING,
        TRACKING,
        RESETTING,
        GLOBAL_RELOCALIZING,
        MAPPING,
        LOOP_RELOCALIZING,
        END
    };

    app::NodeConfig config;
    std::optional<PriorMap> prior_map; // 无图模式下为空
    ScanWindow scan_window;

    Relocalizer relocalizer;
    GlobalRelocalizer global_relocalizer;
    Tracker tracker;
    DriftFilter drift_filter;
    KeyframeGraph keyframe_graph;
    DivergenceMonitor divergence_monitor;
    TransformSmoother smoother;

    // 工作线程持有 relocalizer / tracker / keyframe_graph，任务未完成时 executor 线程不访问它们
    // 声明在模块之后：析构时先等待任务结束，再销毁模块
    std::future<RelocalizationJob> relocalization_job;
    std::future<TrackingJob> tracking_job;
    std::future<MappingJob> mapping_job;

    util::Fsm<State> fsm{State::WAITING};

    rclcpp::TimerBase::SharedPtr runtime_timer;
    rclcpp::TimerBase::SharedPtr output_timer;
    rclcpp::TimerBase::SharedPtr debug_pointcloud_timer;

    std::unique_ptr<tf2_ros::Buffer> tf_buffer;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr origin_pointcloud_publisher;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr mapped_pointcloud_publisher;

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_subscription;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_subscription;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr reset_client;

    // 重定位触发（FIFO）：导航端向 /tmp/rmcs-localization/relocalize/trigger 写入 "red"/"blue"
    // FIFO 线程仅置原子 flag，实际状态切换由 executor 线程在状态机中完成
    std::thread service_thread;
    std::atomic<bool> stop_service{false};
    std::atomic<int> relocalize_request{0}; // 0=none, 1=red, 2=blue

    // 以下状态仅 executor 线程访问，无竞争
    static constexpr auto kOdometryResetTimeout = std::chrono::seconds{3};

    HealthStateMachine health;              // 5 态健康模型 + 单调代次隔离
    std::string current_mode;               // red / blue / recovery / global
    Eigen::Isometry3f relocalization_guess{Eigen::Isometry3f::Identity()};
    Eigen::Isometry3f world_from_odom{Eigen::Isometry3f::Identity()};
    Eigen::Isometry3f last_trusted_world_from_base{Eigen::Isometry3f::Identity()};
    bool localized = false;
    int recovery_failures = 0;
    int loop_relocalization_attempts = 0;
    double latest_tracking_stamp = 0.0;
    double latest_pointcloud_stamp = 0.0;

    // 重置前已发出的点云属于旧 odom 系，重置完成后丢弃不晚于该时刻的点云（与点云消息同时间基）
    double discard_pointcloud_before = 0.0;
    bool odometry_reset_pending = false;
    bool odometry_reset_done = false;
    std::chrono::steady_clock::time_point odometry_reset_sent_time{};

    std::shared_ptr<PointCloud> latest_origin_pointcloud = std::make_shared<PointCloud>();
    std::shared_ptr<PointCloud> latest_mapped_pointcloud = std::make_shared<PointCloud>();

    LocalizationNode()
        : rclcpp::Node("rmcs_localization", rmcs::util::NodeOptions{})
        , config(app::load_node_config(*this))
        , scan_window(std::max({config.collect_duration, config.tracking_window, config.keyframe_window})) {
        if (config.use_prior_map) {
            prior_map.emplace(config.map_path);
            relocalizer.initialize(config.relocalizer);
            global_relocalizer.initialize(config.global_relocalizer, *prior_map);
            tracker.initialize(config.tracker, *prior_map);
        } else {
            keyframe_graph.initialize(config.keyframe_graph);
        }
        drift_filter.initialize(config.drift_filter);
        divergence_monitor.initialize(config.divergence_monitor);
        smoother.initialize(config.smoother);

        fsm.use<State::WAITING>([this]() -> State {
            if (!accept_request()) {
                return State::WAITING;
            }
            return prior_map ? State::RELOCALIZING : start_mapping();
        });
        fsm.use<State::RELOCALIZING>([this]() -> State {
            if (!relocalization_job.valid()) {
                start_relocalization();
                return State::RELOCALIZING;
            }
            if (!is_ready(relocalization_job)) {
                return State::RELOCALIZING;
            }
            return finish_relocalization(relocalization_job.get());
        });
        fsm.use<State::TRACKING>([this]() -> State {
            if (tracking_job.valid()) {
                if (!is_ready(tracking_job)) {
                    return State::TRACKING;
                }
                finish_tracking(tracking_job.get());
            }
            if (const auto& reason = divergence_monitor.check_timeout()) {
                log::error("odometry fault: %s", reason->c_str());
                health.on_fault(*reason);
                return State::RESETTING;
            }
            if (accept_request()) {
                return State::RELOCALIZING;
            }
            if (health.status() == HealthStatus::SUSPECT) {
                log::warn(
                    "tracking suspect after %d rejections, start recovery",
                    health.consecutive_conflicts());
                current_mode = "recovery";
                relocalization_guess = world_from_odom;
                return State::RELOCALIZING;
            }
            start_tracking();
            return State::TRACKING;
        });
        fsm.use<State::RESETTING>(
            [this] {
                if (health.status() != HealthStatus::LOST) {
                    health.on_fault("entering resetting state");
                }
                odometry_reset_done = false;
                odometry_reset_pending = false;
                loop_relocalization_attempts = 0;
            },
            [this]() -> State {
                if (accept_request()) {
                    return prior_map ? State::RELOCALIZING : start_mapping();
                }
                if (odometry_reset_done) {
                    return prior_map ? State::GLOBAL_RELOCALIZING : State::LOOP_RELOCALIZING;
                }
                if (odometry_reset_pending
                    && std::chrono::steady_clock::now() - odometry_reset_sent_time
                           >= kOdometryResetTimeout) {
                    log::warn("odometry reset request timed out, retrying");
                    odometry_reset_pending = false;
                }
                if (!odometry_reset_pending) {
                    request_odometry_reset();
                }
                return State::RESETTING;
            });
        fsm.use<State::GLOBAL_RELOCALIZING>([this]() -> State {
            if (!relocalization_job.valid()) {
                if (accept_request()) {
                    return State::RELOCALIZING;
                }
                start_global_relocalization();
                return State::GLOBAL_RELOCALIZING;
            }
            if (!is_ready(relocalization_job)) {
                return State::GLOBAL_RELOCALIZING;
            }
            return finish_global_relocalization(relocalization_job.get());
        });
        fsm.use<State::MAPPING>([this]() -> State {
            if (mapping_job.valid()) {
                if (!is_ready(mapping_job)) {
                    return State::MAPPING;
                }
                finish_mapping(mapping_job.get());
            }
            if (const auto& reason = divergence_monitor.check_timeout()) {
                log::error("odometry fault: %s", reason->c_str());
                health.on_fault(*reason);
                return State::RESETTING;
            }
            if (accept_request()) {
                return start_mapping();
            }
            start_keyframe();
            return State::MAPPING;
        });
        fsm.use<State::LOOP_RELOCALIZING>([this]() -> State {
            if (!mapping_job.valid()) {
                if (accept_request()) {
                    return start_mapping();
                }
                start_loop_relocalization();
                return State::LOOP_RELOCALIZING;
            }
            if (!is_ready(mapping_job)) {
                return State::LOOP_RELOCALIZING;
            }
            return finish_loop_relocalization(mapping_job.get());
        });

        tf_buffer = std::make_unique<tf2_ros::Buffer>(get_clock());
        tf_listener = std::make_unique<tf2_ros::TransformListener>(*tf_buffer);
        tf_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        origin_pointcloud_publisher = create_publisher<sensor_msgs::msg::PointCloud2>(
            "/rmcs_localization/origin_pointcloud", 10);
        mapped_pointcloud_publisher = create_publisher<sensor_msgs::msg::PointCloud2>(
            "/rmcs_localization/mapped_pointcloud", 10);

        pointcloud_subscription = create_subscription<sensor_msgs::msg::PointCloud2>(
            config.pointcloud_topic, rclcpp::SensorDataQoS(),
            [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg) {
                const auto stamp = rclcpp::Time{msg->header.stamp}.seconds();
                latest_pointcloud_stamp = std::max(latest_pointcloud_stamp, stamp);
                if (stamp <= discard_pointcloud_before) {
                    return;
                }
                auto cloud = std::make_shared<PointCloud>();
                pcl::fromROSMsg(*msg, *cloud);
                scan_window.push(stamp, std::move(cloud));
            });

        odometry_subscription = create_subscription<nav_msgs::msg::Odometry>(
            config.odometry_topic, rclcpp::SensorDataQoS(),
            [this](const nav_msgs::msg::Odometry::ConstSharedPtr& msg) {
                const auto& position = msg->pose.pose.position;
                divergence_monitor.push(
                    rclcpp::Time{msg->header.stamp}.seconds(),
                    Eigen::Vector3d{position.x, position.y, position.z});
            });

        reset_client = create_client<std_srvs::srv::Trigger>(config.reset_service);

        service_thread = std::thread{[this] {
            auto service = util::make_service<"relocalize">(
                util::make_action<"trigger">([this](std::string_view data) {
                    if (data.starts_with("red")) {
                        relocalize_request.store(1, std::memory_order_relaxed);
                    } else if (data.starts_with("blue")) {
                        relocalize_request.store(2, std::memory_order_relaxed);
                    } else {
                        log::warn(
                            "unknown relocalize trigger: %.*s", static_cast<int>(data.size()),
                            data.data());
                    }
                }));
            log::info("relocalize trigger fifo at /tmp/rmcs-localization/relocalize/");
            while (!stop_service.load(std::memory_order_relaxed)) {
                service.spin_once();
                std::this_thread::sleep_for(std::chrono::milliseconds{100});
            }
        }};

        log::info(
            "initialized with map=%s, pointcloud_topic=%s, frames=(%s -> %s -> %s), "
            "mode=%s, scan context descriptors=%zu",
            config.map_path.c_str(), config.pointcloud_topic.c_str(), config.world_frame.c_str(),
            config.odom_frame.c_str(), config.base_frame.c_str(),
            prior_map ? "prior map" : "mapless", global_relocalizer.size());

        using namespace std::chrono_literals;
        runtime_timer = create_wall_timer(50ms, [this] { fsm.spin_once(); });
        output_timer = create_wall_timer(
            std::chrono::duration<double>{config.output_period}, [this] { publish_transform(); });
        debug_pointcloud_timer = create_wall_timer(1s, [this] { publish_debug_pointclouds(); });
    }

    ~LocalizationNode() {
        stop_service.store(true, std::memory_order_relaxed);
        if (service_thread.joinable())
            service_thread.join();
    }

    // 取走待处理的触发请求：推进代次并清空点云窗口，保证重定位只使用触发之后的数据
    auto accept_request() -> bool {
        const auto request = relocalize_request.exchange(0, std::memory_order_relaxed);
        if (request == 0) {
            return false;
        }
        const auto generation = health.advance_generation();
        current_mode = request == 1 ? "red" : "blue";
        relocalization_guess = config.initial_world_to_odom(current_mode);
        scan_window.clear();
        log::info(
            "received %s relocalization request (gen=%lu)", current_mode.c_str(),
            static_cast<unsigned long>(generation));
        return true;
    }

    template <typename T>
    static auto is_ready(const std::future<T>& future) -> bool {
        return future.wait_for(std::chrono::seconds{0}) == std::future_status::ready;
    }

    auto start_relocalization() -> void {
        if (!scan_window.covers(config.collect_duration)) {
            return;
        }
        const auto odom_from_base = lookup_odom_from_base(scan_window.latest_stamp());
        if (!odom_from_base) {
            return;
        }

        auto scan = scan_window.merge(config.collect_duration);
        const auto generation = health.generation();
        log::info("relocalizing (%s) with %zu points", current_mode.c_str(), scan.size());

        relocalization_job = std::async(
            std::launch::async,
            [this, generation, scan = std::move(scan), guess = relocalization_guess,
             odom_from_base = *odom_from_base]() mutable {
                auto result = relocalizer.relocalize(
                    *prior_map, scan, guess, odom_from_base.translation());
                return RelocalizationJob{
                    generation, std::move(scan), odom_from_base, std::move(result)};
            });
    }

    auto finish_relocalization(const RelocalizationJob& job) -> State {
        if (job.generation != health.generation()) {
            log::warn(
                "discarded stale relocalization job (gen=%lu, current=%lu)",
                static_cast<unsigned long>(job.generation),
                static_cast<unsigned long>(health.generation()));
            return localized ? State::TRACKING : State::WAITING;
        }
        latest_origin_pointcloud = relocalizer.local_map();
        if (!job.result) {
            log::error("relocalization rejected: %s", job.result.error().c_str());
            report_relocalization(
                std::format("FAILED mode={}, {}", current_mode, job.result.error()));
            if (current_mode != "recovery") {
                return localized ? State::TRACKING : State::WAITING;
            }
            // 恢复连续失败说明里程计已偏出局部重定位的收敛范围，交给前端重置 + 全局重定位
            if (++recovery_failures >= config.max_recovery_failures) {
                log::error("recovery failed %d times, reset odometry", recovery_failures);
                health.on_fault(
                    std::format("recovery failed {} times", recovery_failures));
                return State::RESETTING;
            }
            return State::TRACKING;
        }
        apply_relocalization(job, *job.result);
        return State::TRACKING;
    }

    // 前端重置后 odom 原点落在重置时的 base_link 处，先用最后可信位姿近似 world->odom，
    // 并以点云消息自身时间基丢弃旧 odom 系下的点云与 TF，避免与新 odom 系混用
    auto request_odometry_reset() -> void {
        if (!reset_client->service_is_ready()) {
            return;
        }
        odometry_reset_pending = true;
        odometry_reset_sent_time = std::chrono::steady_clock::now();
        const auto reset_generation = health.generation();
        reset_client->async_send_request(
            std::make_shared<std_srvs::srv::Trigger::Request>(),
            [this, reset_generation](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
                if (reset_generation != health.generation()) {
                    log::warn("discarded stale odometry reset response");
                    return;
                }
                const auto response = future.get();
                if (!response || !response->success) {
                    log::error(
                        "odometry reset rejected: %s",
                        response ? response->message.c_str() : "null response");
                    odometry_reset_pending = false;
                    return;
                }
                discard_pointcloud_before = latest_pointcloud_stamp;
                scan_window.clear();
                tf_buffer->clear();
                world_from_odom = lie::level(last_trusted_world_from_base);
                smoother.reset(world_from_odom);
                odometry_reset_done = true;
                log::warn("odometry reset accepted, waiting for global relocalization");
            });
    }

    auto start_global_relocalization() -> void {
        if (!scan_window.covers(config.collect_duration)) {
            return;
        }
        const auto stamp = scan_window.latest_stamp();
        const auto odom_from_base = lookup_odom_from_base(stamp);
        if (!odom_from_base) {
            return;
        }
        current_mode = "global";
        auto scan = scan_window.merge(config.collect_duration);
        const auto generation = health.generation();
        log::info("global relocalizing with %zu points", scan.size());

        relocalization_job = std::async(
            std::launch::async,
            [this, generation, scan = std::move(scan),
             hint = last_trusted_world_from_base.translation(),
             odom_from_base = *odom_from_base]() mutable {
                auto result = global_relocalizer.relocalize(
                    relocalizer, *prior_map, scan, odom_from_base.translation(), hint);
                return RelocalizationJob{
                    generation, std::move(scan), odom_from_base, std::move(result)};
            });
    }

    auto finish_global_relocalization(const RelocalizationJob& job) -> State {
        if (job.generation != health.generation()) {
            log::warn(
                "discarded stale global relocalization job (gen=%lu, current=%lu)",
                static_cast<unsigned long>(job.generation),
                static_cast<unsigned long>(health.generation()));
            return State::GLOBAL_RELOCALIZING;
        }
        latest_origin_pointcloud = relocalizer.local_map();
        if (!job.result) {
            // 换一批新的点云再试：同一位置反复检索得到的候选不会变化
            log::error("global relocalization rejected: %s", job.result.error().c_str());
            report_relocalization(std::format("FAILED mode=global, {}", job.result.error()));
            scan_window.clear();
            return State::GLOBAL_RELOCALIZING;
        }
        apply_relocalization(job, *job.result);
        return State::TRACKING;
    }

    auto apply_relocalization(const RelocalizationJob& job, const Registration::Result& result)
        -> void {
        const auto& [_, scan, odom_from_base, __] = job;

        // scan 在 odom 系、地图在 world 系，配准结果即 world->odom
        // 重定位意味着旧估计不可信，推进代次并直接跳变到新结果
        health.on_relocalization_succeeded(std::format("relocalization ({}) succeeded", current_mode));
        world_from_odom = result.transformation;
        last_trusted_world_from_base = world_from_odom * odom_from_base;
        drift_filter.reset(world_from_odom, odom_from_base);
        divergence_monitor.reset();
        smoother.reset(world_from_odom);
        localized = true;
        recovery_failures = 0;
        update_mapped_pointcloud(scan);

        const auto& R = world_from_odom.rotation();
        const auto t = world_from_odom.translation();
        constexpr auto deg = 180.0f / std::numbers::pi_v<float>;
        const auto roll = std::atan2(R(2, 1), R(2, 2)) * deg;
        const auto pitch = std::atan2(-R(2, 0), std::hypot(R(2, 1), R(2, 2))) * deg;
        const auto yaw = std::atan2(R(1, 0), R(0, 0)) * deg;
        log::info(
            "relocalization (%s) result: fitness=%.4f, world_from_odom t=(%.3f, %.3f, %.3f) m, "
            "rpy=(%.2f, %.2f, %.2f) deg",
            current_mode.c_str(), result.fitness, t.x(), t.y(), t.z(), roll, pitch, yaw);
        report_relocalization(std::format(
            "SUCCESS mode={}, fitness={:.4f}, t=({:.3f}, {:.3f}, {:.3f}) m, yaw={:.2f} deg",
            current_mode, result.fitness, t.x(), t.y(), t.z(), yaw));
    }

    // 无图模式以开局 red/blue 初始位姿定义 world，重新触发时从头建图
    auto start_mapping() -> State {
        health.on_relocalization_succeeded("mapping started");
        world_from_odom = relocalization_guess;
        keyframe_graph.reset(world_from_odom);
        smoother.reset(world_from_odom);
        divergence_monitor.reset();
        localized = true;
        log::info("mapping started (%s)", current_mode.c_str());
        return State::MAPPING;
    }

    auto start_keyframe() -> void {
        if (!scan_window.covers(config.keyframe_window)) {
            return;
        }
        const auto odom_from_base = lookup_odom_from_base(scan_window.latest_stamp());
        if (!odom_from_base || !keyframe_graph.needs_keyframe(*odom_from_base)) {
            return;
        }

        const auto generation = health.generation();
        mapping_job = std::async(
            std::launch::async,
            [this, generation, scan = scan_window.merge(config.keyframe_window),
             odom_from_base = *odom_from_base]() mutable {
                auto result = std::expected<KeyframeGraph::Update, std::string>{
                    keyframe_graph.add_keyframe(scan, odom_from_base)};
                return MappingJob{
                    generation, std::move(scan), odom_from_base, std::move(result)};
            });
    }

    auto finish_mapping(const MappingJob& job) -> void {
        if (job.generation != health.generation()) {
            log::warn(
                "discarded stale mapping job (gen=%lu, current=%lu)",
                static_cast<unsigned long>(job.generation),
                static_cast<unsigned long>(health.generation()));
            return;
        }
        const auto& update = *job.result;
        world_from_odom = update.world_from_odom;
        last_trusted_world_from_base = world_from_odom * job.odom_from_base;
        smoother.set_target(world_from_odom);
        update_mapped_pointcloud(job.scan);
        if (update.loop) {
            log::info(
                "loop closed with keyframe %zu (keyframes=%zu)", *update.loop,
                keyframe_graph.size());
        }
    }

    // 多次找不到回环时，以最后可信位姿近似接续新 odom 系，之后回到走过的地方再由回环修正
    auto start_loop_relocalization() -> void {
        if (!scan_window.covers(config.collect_duration)) {
            return;
        }
        const auto odom_from_base = lookup_odom_from_base(scan_window.latest_stamp());
        if (!odom_from_base) {
            return;
        }
        current_mode = "loop";
        const auto bridge_on_failure =
            ++loop_relocalization_attempts >= config.max_loop_relocalization_attempts;
        auto scan = scan_window.merge(config.collect_duration);
        const auto generation = health.generation();
        log::info(
            "loop relocalizing with %zu points (attempt %d/%d)", scan.size(),
            loop_relocalization_attempts, config.max_loop_relocalization_attempts);

        mapping_job = std::async(
            std::launch::async,
            [this, generation, scan = std::move(scan), odom_from_base = *odom_from_base,
             hint = last_trusted_world_from_base.translation(), estimate = world_from_odom,
             bridge_on_failure]() mutable {
                auto result = keyframe_graph.relocalize(scan, odom_from_base, hint);
                if (!result && bridge_on_failure) {
                    result = keyframe_graph.bridge(scan, odom_from_base, estimate);
                }
                return MappingJob{
                    generation, std::move(scan), odom_from_base, std::move(result)};
            });
    }

    auto finish_loop_relocalization(const MappingJob& job) -> State {
        if (job.generation != health.generation()) {
            log::warn(
                "discarded stale loop relocalization job (gen=%lu, current=%lu)",
                static_cast<unsigned long>(job.generation),
                static_cast<unsigned long>(health.generation()));
            return State::LOOP_RELOCALIZING;
        }
        if (!job.result) {
            log::error("loop relocalization rejected: %s", job.result.error().c_str());
            scan_window.clear();
            return State::LOOP_RELOCALIZING;
        }

        // 新 odom 系与旧估计无关，推进代次并直接跳变
        health.on_relocalization_succeeded("loop relocalization succeeded");
        world_from_odom = job.result->world_from_odom;
        last_trusted_world_from_base = world_from_odom * job.odom_from_base;
        smoother.reset(world_from_odom);
        divergence_monitor.reset();
        update_mapped_pointcloud(job.scan);
        if (job.result->loop) {
            log::info("loop relocalization joined keyframe %zu", *job.result->loop);
        } else {
            log::warn("no loop found, bridged to the last trusted pose");
        }
        return State::MAPPING;
    }

    auto start_tracking() -> void {
        if (!scan_window.covers(config.tracking_window)) {
            return;
        }
        const auto stamp = scan_window.latest_stamp();
        if (stamp - latest_tracking_stamp < config.tracking_period) {
            return;
        }
        const auto odom_from_base = lookup_odom_from_base(stamp);
        if (!odom_from_base) {
            return;
        }
        latest_tracking_stamp = stamp;

        const auto generation = health.generation();
        tracking_job = std::async(
            std::launch::async,
            [this, generation, scan = scan_window.merge(config.tracking_window),
             guess = world_from_odom, odom_from_base = *odom_from_base]() mutable {
                auto result = tracker.track(scan, guess);
                return TrackingJob{
                    generation, std::move(scan), odom_from_base, std::move(result)};
            });
    }

    auto finish_tracking(const TrackingJob& job) -> void {
        if (job.generation != health.generation()) {
            log::warn(
                "discarded stale tracking job (gen=%lu, current=%lu)",
                static_cast<unsigned long>(job.generation),
                static_cast<unsigned long>(health.generation()));
            return;
        }
        drift_filter.predict(job.odom_from_base);
        const auto estimate = job.result.and_then([this](const Tracker::Observation& observation) {
            return drift_filter.update(observation.world_from_odom, observation.information);
        });
        if (!estimate) {
            reject_observation(estimate.error());
            return;
        }

        health.on_tracking_accepted();
        world_from_odom = *estimate;
        last_trusted_world_from_base = world_from_odom * job.odom_from_base;
        smoother.set_target(world_from_odom);
        update_mapped_pointcloud(job.scan);
    }

    // 弱观测只说明此刻缺少信息，继续沿用里程计；只有连续冲突才降级并在达阈值后进入 SUSPECT
    auto reject_observation(const Rejection& rejection) -> void {
        if (rejection.kind == Rejection::Kind::WEAK) {
            log::warn("weak observation skipped: %s", rejection.reason.c_str());
            return;
        }
        health.on_tracking_conflict(rejection.reason, config.max_tracking_failures);
        log::warn(
            "tracking rejected (%d/%d, health=%s): %s", health.consecutive_conflicts(),
            config.max_tracking_failures, HealthStateMachine::status_name(health.status()),
            rejection.reason.c_str());
    }

    auto lookup_odom_from_base(double stamp) const -> std::optional<Eigen::Isometry3f> {
        // 浮点转纳秒会略晚于真实时间戳，与最新数据恰好相等时 tf2 判为向未来外推
        const auto time = tf2::TimePoint{std::chrono::duration_cast<tf2::Duration>(
            std::chrono::duration<double>{stamp - 1e-3})};
        try {
            const auto transform =
                tf_buffer->lookupTransform(config.odom_frame, config.base_frame, time);
            return Eigen::Isometry3f{tf2::transformToEigen(transform).matrix().cast<float>()};
        } catch (const tf2::TransformException& e) {
            log::warn("failed to lookup odom -> base: %s", e.what());
            return std::nullopt;
        }
    }

    auto publish_transform() -> void {
        // 首次定位成功前不发布 TF，避免下游导航误以为定位已就绪
        if (!localized) {
            return;
        }
        const auto dt = health.tf_frozen() ? 0.0f : static_cast<float>(config.output_period);
        const auto& output = smoother.step(dt);

        // 时间戳前推一小段：下游按最新传感器时间查询 world -> odom 时无需等待下一次发布
        auto msg = geometry_msgs::msg::TransformStamped{};
        msg.header.stamp = now() + rclcpp::Duration::from_seconds(config.output_stamp_offset);
        msg.header.frame_id = config.world_frame;
        msg.child_frame_id = config.odom_frame;
        util::convert_orientation(Eigen::Quaternionf{output.rotation()}, msg.transform.rotation);
        util::convert_translation(
            Eigen::Translation3f{output.translation()}, msg.transform.translation);
        tf_broadcaster->sendTransform(msg);
    }

    // 结果经 FIFO 回传给导航端（导航端未启动时 open 失败，仅本地日志）
    auto report_relocalization(const std::string& text) const -> void {
        if (const auto fd = ::open("/tmp/rmcs-navigation/relocalize/result", O_WRONLY | O_NONBLOCK);
            fd >= 0) {
            std::ignore = ::write(fd, text.data(), text.size());
            ::close(fd);
        } else {
            log::warn("failed to open relocalize result fifo");
        }
    }

    auto update_mapped_pointcloud(const PointCloud& scan) -> void {
        auto mapped = std::make_shared<PointCloud>();
        pcl::transformPointCloud(scan, *mapped, world_from_odom.matrix());
        latest_mapped_pointcloud = mapped;
    }

    auto publish_debug_pointclouds() -> void {
        auto stamp = now();

        if (!latest_origin_pointcloud->empty()) {
            auto msg = sensor_msgs::msg::PointCloud2{};
            pcl::toROSMsg(*latest_origin_pointcloud, msg);
            msg.header.stamp = stamp;
            msg.header.frame_id = config.world_frame;
            origin_pointcloud_publisher->publish(msg);
        }

        if (!latest_mapped_pointcloud->empty()) {
            auto msg = sensor_msgs::msg::PointCloud2{};
            pcl::toROSMsg(*latest_mapped_pointcloud, msg);
            msg.header.stamp = stamp;
            msg.header.frame_id = config.world_frame;
            mapped_pointcloud_publisher->publish(msg);
        }
    }
};

} // namespace rmcs

auto main(int argc, char* argv[]) -> int {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<rmcs::LocalizationNode>());
    rclcpp::shutdown();
    return 0;
}
