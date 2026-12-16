#pragma once

#include "app/config.hh"
#include "app/frontend_adapter.hh"
#include "app/publisher.hh"
#include "app/reset_coordinator.hh"
#include "app/trigger_service.hh"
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
#include "util/fsm.hh"

#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
#include <rmcs_localization/srv/save_map_bundle.hpp>

#include <cstdint>
#include <expected>
#include <future>
#include <optional>
#include <string>

namespace rmcs::app {

// 定位节点（Coordinator）：只负责接线与调度，算法细节位于各模块
// - Relocalizer：开局触发 / 跟踪丢失时，在初值附近重定位
// - GlobalRelocalizer：前端重置后，用 Scan Context 检索候选再重定位
// - Tracker：周期性配准先验地图并做质量门控
// - DriftFilter：估计 world -> odom 的漂移，融合配准观测
// - KeyframeGraph：无先验地图时的关键帧位姿图与回环
// - DivergenceMonitor：检测前端发散与断流
// - TransformSmoother：限速输出 world -> odom
// ROS 侧的输入 / 输出 / 触发 / 前端重置分别由 FrontendAdapter / Publisher / TriggerService /
// ResetCoordinator 负责。配准在工作线程中执行，结果回到 executor 线程处理并提交，避免阻塞 TF 输出
class LocalizationNode : public rclcpp::Node {
public:
    LocalizationNode();

private:
    using PointCloud = Registration::PointCloud;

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

    // WAITING：等待开局触发；RESETTING：前端发散或恢复失败，请求前端重置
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
    static auto state_name(State state) -> const char*;

    auto register_states() -> void;
    auto spin_once() -> void;

    auto accept_request() -> bool;

    auto start_relocalization() -> void;
    auto finish_relocalization(const RelocalizationJob& job) -> State;
    auto start_global_relocalization() -> void;
    auto finish_global_relocalization(const RelocalizationJob& job) -> State;
    auto apply_relocalization(const RelocalizationJob& job, const Registration::Result& result)
        -> void;

    auto start_mapping() -> State;
    auto start_keyframe() -> void;
    auto finish_mapping(const MappingJob& job) -> void;
    auto start_loop_relocalization() -> void;
    auto finish_loop_relocalization(const MappingJob& job) -> State;
    auto handle_save_map_bundle(
        const std::shared_ptr<rmcs_localization::srv::SaveMapBundle::Request>& request,
        const std::shared_ptr<rmcs_localization::srv::SaveMapBundle::Response>& response) -> void;

    auto start_tracking() -> void;
    auto finish_tracking(const TrackingJob& job) -> void;
    auto reject_observation(const Rejection& rejection) -> void;

    auto on_odometry_reset() -> void;
    auto publish_output() -> void;
    auto update_mapped_pointcloud(const PointCloud& scan) -> void;

    template <typename T>
    static auto is_ready(const std::future<T>& future) -> bool {
        return future.wait_for(std::chrono::seconds{0}) == std::future_status::ready;
    }

    NodeConfig config;
    std::optional<PriorMap> prior_map; // 无图模式下为空
    ScanWindow scan_window;

    Relocalizer relocalizer;
    GlobalRelocalizer global_relocalizer;
    Tracker tracker;
    DriftFilter drift_filter;
    KeyframeGraph keyframe_graph;
    DivergenceMonitor divergence_monitor;
    TransformSmoother smoother;
    HealthStateMachine health; // 5 态健康模型 + 单调代次隔离

    util::Fsm<State> fsm{State::WAITING};

    // 以下状态仅 executor 线程访问，无竞争
    std::string current_mode; // red / blue / recovery / global / loop
    Eigen::Isometry3f relocalization_guess{Eigen::Isometry3f::Identity()};
    Eigen::Isometry3f world_from_odom{Eigen::Isometry3f::Identity()};
    Eigen::Isometry3f last_trusted_world_from_base{Eigen::Isometry3f::Identity()};
    bool localized = false;
    int recovery_failures = 0;
    int loop_relocalization_attempts = 0;
    double latest_tracking_stamp = 0.0;

    Publisher publisher;
    FrontendAdapter frontend;
    ResetCoordinator reset;
    TriggerService trigger;

    rclcpp::Service<rmcs_localization::srv::SaveMapBundle>::SharedPtr save_map_bundle_service;
    rclcpp::TimerBase::SharedPtr runtime_timer;
    rclcpp::TimerBase::SharedPtr output_timer;

    // 工作线程持有 relocalizer / tracker / keyframe_graph，任务未完成时 executor 线程不访问它们
    // 声明在最后：析构时先等待任务结束，再销毁模块
    std::future<RelocalizationJob> relocalization_job;
    std::future<TrackingJob> tracking_job;
    std::future<MappingJob> mapping_job;
};

} // namespace rmcs::app
