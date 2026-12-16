#include "app/localization_node.hh"
#include "common/lie.hh"
#include "util/logger.hh"
#include "util/parameter.hh"

#include <pcl/common/transforms.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <filesystem>
#include <format>
#include <numbers>
#include <tuple>

namespace rmcs::app {

namespace {

using log = util::Log<[] { return "rmcs_localization"; }>;

} // namespace

LocalizationNode::LocalizationNode()
    : rclcpp::Node("rmcs_localization", util::NodeOptions{})
    , config(load_node_config(*this))
    , scan_window(std::max({config.collect_duration, config.tracking_window, config.keyframe_window}))
    , publisher(*this, config)
    , frontend(
          *this, config.frontend, config.odom_frame, config.base_frame,
          [this](double stamp, std::shared_ptr<const PointCloud> cloud) {
              scan_window.push(stamp, std::move(cloud));
          },
          [this](double stamp, const Eigen::Vector3d& position) {
              divergence_monitor.push(stamp, position);
          })
    , reset(
          *this, config.frontend.reset_service, config.frontend.reset_timeout,
          [this] { return health.generation(); }, [this] { on_odometry_reset(); })
    , trigger(*this) {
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

    register_states();

    save_map_bundle_service = create_service<rmcs_localization::srv::SaveMapBundle>(
        "~/save_map_bundle",
        [this](
            const std::shared_ptr<rmcs_localization::srv::SaveMapBundle::Request>& request,
            const std::shared_ptr<rmcs_localization::srv::SaveMapBundle::Response>& response) {
            handle_save_map_bundle(request, response);
        });

    log::info(
        "initialized with map=%s, %s, frames=(%s -> %s -> %s), mode=%s, "
        "scan context descriptors=%zu (%s), debug clouds=%s",
        config.map_path.c_str(), frontend.describe().c_str(), config.world_frame.c_str(),
        config.odom_frame.c_str(), config.base_frame.c_str(),
        prior_map ? "prior map" : "mapless", global_relocalizer.size(),
        global_relocalizer.loaded_from_bundle() ? "bundle" : "generated",
        config.debug.publish_registration_clouds ? "on" : "off");

    using namespace std::chrono_literals;
    runtime_timer = create_wall_timer(50ms, [this] { spin_once(); });
    output_timer = create_wall_timer(
        std::chrono::duration<double>{config.output_period}, [this] { publish_output(); });
}

auto LocalizationNode::state_name(State state) -> const char* {
    switch (state) {
        case State::WAITING:
            return "WAITING";
        case State::RELOCALIZING:
            return "RELOCALIZING";
        case State::TRACKING:
            return "TRACKING";
        case State::RESETTING:
            return "RESETTING";
        case State::GLOBAL_RELOCALIZING:
            return "GLOBAL_RELOCALIZING";
        case State::MAPPING:
            return "MAPPING";
        case State::LOOP_RELOCALIZING:
            return "LOOP_RELOCALIZING";
        case State::END:
            return "END";
    }
    return "UNKNOWN";
}

auto LocalizationNode::spin_once() -> void {
    fsm.spin_once();
    publisher.publish_state({
        .health = health.snapshot(),
        .phase = state_name(fsm.current()),
        .mode = current_mode,
        .localized = localized,
    });
}

auto LocalizationNode::register_states() -> void {
    fsm.use<State::WAITING>([this]() -> State {
        if (!accept_request()) {
            return State::WAITING;
        }
        return prior_map ? State::RELOCALIZING : start_mapping();
    });
    fsm.use<State::RELOCALIZING>([this]() -> State {
        if (!relocalization_job.valid()) {
            accept_request();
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
            loop_relocalization_attempts = 0;
            reset.begin();
            if (!reset.available()) {
                scan_window.clear();
                log::warn("frontend has no reset service, relocalizing in the current odom frame");
            }
        },
        [this]() -> State {
            if (accept_request()) {
                return prior_map ? State::RELOCALIZING : start_mapping();
            }
            // 前端不支持重置时直接在当前 odom 系下全局重定位
            if (!reset.available() || reset.done()) {
                return prior_map ? State::GLOBAL_RELOCALIZING : State::LOOP_RELOCALIZING;
            }
            reset.spin_once();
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
}

// 取走待处理的触发请求：推进代次并清空点云窗口，保证重定位只使用触发之后的数据
auto LocalizationNode::accept_request() -> bool {
    const auto request = trigger.take();
    if (!request) {
        return false;
    }
    const auto generation = health.advance_generation();
    current_mode = TriggerService::name(*request);
    relocalization_guess = config.initial_world_to_odom(current_mode);
    scan_window.clear();
    log::info(
        "received %s relocalization request (gen=%lu)", current_mode.c_str(),
        static_cast<unsigned long>(generation));
    return true;
}

auto LocalizationNode::start_relocalization() -> void {
    if (!scan_window.covers(config.collect_duration)) {
        return;
    }
    const auto odom_from_base = frontend.lookup_odom_from_base(scan_window.latest_stamp());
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
            auto result =
                relocalizer.relocalize(*prior_map, scan, guess, odom_from_base.translation());
            return RelocalizationJob{generation, std::move(scan), odom_from_base, std::move(result)};
        });
}

auto LocalizationNode::finish_relocalization(const RelocalizationJob& job) -> State {
    if (job.generation != health.generation()) {
        log::warn(
            "discarded stale relocalization job (gen=%lu, current=%lu)",
            static_cast<unsigned long>(job.generation),
            static_cast<unsigned long>(health.generation()));
        return localized ? State::TRACKING : State::WAITING;
    }
    publisher.set_origin_cloud(relocalizer.local_map());
    if (!job.result) {
        log::error("relocalization rejected: %s", job.result.error().c_str());
        publisher.report_relocalization(
            std::format("FAILED mode={}, {}", current_mode, job.result.error()));
        if (current_mode != "recovery") {
            return localized ? State::TRACKING : State::WAITING;
        }
        // 恢复连续失败说明里程计已偏出局部重定位的收敛范围，交给前端重置 + 全局重定位
        if (++recovery_failures >= config.max_recovery_failures) {
            log::error("recovery failed %d times, reset odometry", recovery_failures);
            health.on_fault(std::format("recovery failed {} times", recovery_failures));
            return State::RESETTING;
        }
        // 换一批新点云重试局部恢复，避免立刻拿同一帧旧点云连续失败
        scan_window.clear();
        return State::RELOCALIZING;
    }
    apply_relocalization(job, *job.result);
    return State::TRACKING;
}

// 前端重置后 odom 原点落在重置时的 base 处，先用最后可信位姿近似 world -> odom，
// 并隔离旧 odom 系下的点云与位姿，避免与新 odom 系混用
auto LocalizationNode::on_odometry_reset() -> void {
    frontend.isolate();
    scan_window.clear();
    world_from_odom = lie::level(last_trusted_world_from_base);
    smoother.reset(world_from_odom);
    log::warn("odometry reset accepted, waiting for global relocalization");
}

auto LocalizationNode::start_global_relocalization() -> void {
    if (!scan_window.covers(config.collect_duration)) {
        return;
    }
    const auto odom_from_base = frontend.lookup_odom_from_base(scan_window.latest_stamp());
    if (!odom_from_base) {
        return;
    }
    current_mode = "global";
    auto scan = scan_window.merge(config.collect_duration);
    const auto generation = health.generation();
    log::info("global relocalizing with %zu points", scan.size());

    relocalization_job = std::async(
        std::launch::async,
        [this, generation, scan = std::move(scan), hint = last_trusted_world_from_base.translation(),
         odom_from_base = *odom_from_base]() mutable {
            auto result = global_relocalizer.relocalize(
                relocalizer, *prior_map, scan, odom_from_base.translation(), hint);
            return RelocalizationJob{generation, std::move(scan), odom_from_base, std::move(result)};
        });
}

auto LocalizationNode::finish_global_relocalization(const RelocalizationJob& job) -> State {
    if (job.generation != health.generation()) {
        log::warn(
            "discarded stale global relocalization job (gen=%lu, current=%lu)",
            static_cast<unsigned long>(job.generation),
            static_cast<unsigned long>(health.generation()));
        return State::GLOBAL_RELOCALIZING;
    }
    publisher.set_origin_cloud(relocalizer.local_map());
    if (!job.result) {
        // 换一批新的点云再试：同一位置反复检索得到的候选不会变化
        log::error("global relocalization rejected: %s", job.result.error().c_str());
        publisher.report_relocalization(
            std::format("FAILED mode=global, {}", job.result.error()));
        scan_window.clear();
        return State::GLOBAL_RELOCALIZING;
    }
    apply_relocalization(job, *job.result);
    return State::TRACKING;
}

auto LocalizationNode::apply_relocalization(
    const RelocalizationJob& job, const Registration::Result& result) -> void {
    const auto& [_, scan, odom_from_base, __] = job;

    // scan 在 odom 系、地图在 world 系，配准结果即 world -> odom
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
    publisher.report_relocalization(std::format(
        "SUCCESS mode={}, fitness={:.4f}, t=({:.3f}, {:.3f}, {:.3f}) m, yaw={:.2f} deg",
        current_mode, result.fitness, t.x(), t.y(), t.z(), yaw));
}

// 无图模式以开局 red/blue 初始位姿定义 world，重新触发时从头建图
auto LocalizationNode::start_mapping() -> State {
    health.on_relocalization_succeeded("mapping started");
    world_from_odom = relocalization_guess;
    keyframe_graph.reset(world_from_odom);
    smoother.reset(world_from_odom);
    divergence_monitor.reset();
    localized = true;
    log::info("mapping started (%s)", current_mode.c_str());
    return State::MAPPING;
}

auto LocalizationNode::start_keyframe() -> void {
    if (!scan_window.covers(config.keyframe_window)) {
        return;
    }
    const auto odom_from_base = frontend.lookup_odom_from_base(scan_window.latest_stamp());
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
            return MappingJob{generation, std::move(scan), odom_from_base, std::move(result)};
        });
}

auto LocalizationNode::finish_mapping(const MappingJob& job) -> void {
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
            "loop closed with keyframe %zu (keyframes=%zu)", *update.loop, keyframe_graph.size());
    }
}

// 多次找不到回环时，以最后可信位姿近似接续新 odom 系，之后回到走过的地方再由回环修正
auto LocalizationNode::start_loop_relocalization() -> void {
    if (!scan_window.covers(config.collect_duration)) {
        return;
    }
    const auto odom_from_base = frontend.lookup_odom_from_base(scan_window.latest_stamp());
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
            return MappingJob{generation, std::move(scan), odom_from_base, std::move(result)};
        });
}

auto LocalizationNode::finish_loop_relocalization(const MappingJob& job) -> State {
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

auto LocalizationNode::handle_save_map_bundle(
    const std::shared_ptr<rmcs_localization::srv::SaveMapBundle::Request>& request,
    const std::shared_ptr<rmcs_localization::srv::SaveMapBundle::Response>& response) -> void {
    if (prior_map) {
        response->success = false;
        response->message = "save_map_bundle requires mapless mode (use_prior_map=false)";
        log::warn("save_map_bundle rejected: %s", response->message.c_str());
        return;
    }
    if (request->directory.empty()) {
        response->success = false;
        response->message = "directory must not be empty";
        log::warn("save_map_bundle rejected: %s", response->message.c_str());
        return;
    }
    if (!std::isfinite(request->map_voxel)) {
        response->success = false;
        response->message = "map_voxel must be finite";
        log::warn("save_map_bundle rejected: %s", response->message.c_str());
        return;
    }

    // 等待正在进行的关键帧/回环后台任务完成，避免与工作线程并发访问 keyframe_graph
    if (mapping_job.valid()) {
        mapping_job.wait();
        const auto job = mapping_job.get();
        if (fsm.current() == State::MAPPING) {
            finish_mapping(job);
        } else if (fsm.current() == State::LOOP_RELOCALIZING) {
            std::ignore = finish_loop_relocalization(job);
        }
    }

    if (keyframe_graph.size() == 0) {
        response->success = false;
        response->message = "no keyframes collected yet";
        log::warn("save_map_bundle rejected: %s", response->message.c_str());
        return;
    }

    try {
        const auto out_dir = std::filesystem::path{request->directory};
        keyframe_graph.save_bundle(out_dir, request->map_voxel);
        response->success = true;
        response->message = std::format(
            "saved {} keyframes to {}", keyframe_graph.size(), out_dir.string());
        log::info("save_map_bundle: %s", response->message.c_str());
    } catch (const std::exception& e) {
        response->success = false;
        response->message = e.what();
        log::error("save_map_bundle failed: %s", e.what());
    }
}

auto LocalizationNode::start_tracking() -> void {
    if (!scan_window.covers(config.tracking_window)) {
        return;
    }
    const auto stamp = scan_window.latest_stamp();
    if (stamp - latest_tracking_stamp < config.tracking_period) {
        return;
    }
    const auto odom_from_base = frontend.lookup_odom_from_base(stamp);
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
            return TrackingJob{generation, std::move(scan), odom_from_base, std::move(result)};
        });
}

auto LocalizationNode::finish_tracking(const TrackingJob& job) -> void {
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
auto LocalizationNode::reject_observation(const Rejection& rejection) -> void {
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

auto LocalizationNode::publish_output() -> void {
    // 首次定位成功前不发布 TF 与位姿，避免下游导航误以为定位已就绪
    if (!localized) {
        return;
    }
    const auto dt = health.tf_frozen() ? 0.0f : static_cast<float>(config.output_period);
    const auto& output = smoother.step(dt);
    publisher.publish_transform(output);

    // 只有先验地图跟踪时漂移滤波的协方差才有意义
    if (const auto latest = frontend.lookup_latest_odom_from_base()) {
        const auto covariance = prior_map && health.pose_trusted()
                                  ? std::optional{drift_filter.current_covariance()}
                                  : std::nullopt;
        publisher.publish_pose(latest->first, output, latest->second, covariance);
    }
}

auto LocalizationNode::update_mapped_pointcloud(const PointCloud& scan) -> void {
    // 调试点云关闭时跳过整帧变换
    if (!publisher.debug_clouds_enabled()) {
        return;
    }
    auto mapped = std::make_shared<PointCloud>();
    pcl::transformPointCloud(scan, *mapped, world_from_odom.matrix());
    publisher.set_mapped_cloud(std::move(mapped));
}

} // namespace rmcs::app
