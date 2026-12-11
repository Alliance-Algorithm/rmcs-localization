#include "app/config.hh"
#include "util/parameter.hh"

#include <format>
#include <numbers>
#include <stdexcept>
#include <string_view>
#include <vector>

namespace rmcs::app {

namespace {

constexpr auto kDegToRad = std::numbers::pi / 180.0;
constexpr auto kDegToRadF = std::numbers::pi_v<float> / 180.0f;

auto read_transform(
    const util::quick_paramtetr_reader& p, const char* translation_key, const char* orientation_key)
    -> Eigen::Isometry3f {
    const auto translation_values = p(translation_key, std::vector<double>{});
    const auto orientation_values = p(orientation_key, std::vector<double>{});
    if (translation_values.size() != 3 || orientation_values.size() != 4) {
        throw std::invalid_argument{std::format(
            "invalid transform parameters: {} (size={}, expected 3), {} (size={}, expected 4)",
            translation_key, translation_values.size(), orientation_key,
            orientation_values.size())};
    }
    const auto translation = Eigen::Translation3f{
        static_cast<float>(translation_values[0]),
        static_cast<float>(translation_values[1]),
        static_cast<float>(translation_values[2]),
    };
    const auto orientation =
        Eigen::Quaternionf{
            static_cast<float>(orientation_values[0]),
            static_cast<float>(orientation_values[1]),
            static_cast<float>(orientation_values[2]),
            static_cast<float>(orientation_values[3]),
        }
            .normalized();
    return translation * orientation;
}

auto read_registration(const util::quick_paramtetr_reader& p, std::string_view prefix)
    -> Registration::Config {
    auto key = [&](std::string_view name) { return std::format("{}.{}", prefix, name); };
    return {
        .type = p(key("type"), std::string{}),
        .distance_threshold = p(key("distance_threshold"), double{}),
        .threads = p(key("threads"), int{}),
        .voxel_lx = p(key("voxel_grid.lx"), float{}),
        .voxel_ly = p(key("voxel_grid.ly"), float{}),
        .voxel_lz = p(key("voxel_grid.lz"), float{}),
        .outlier_mean_k = p(key("outlier_removal.mean_k"), int{}),
        .outlier_stddev_mul_thresh = p(key("outlier_removal.stddev_mul_thresh"), double{}),
    };
}

auto read_scan_context(const util::quick_paramtetr_reader& p) -> ScanContext::Config {
    return {
        .rings = p("scan_context.rings", int{}),
        .sectors = p("scan_context.sectors", int{}),
        .max_radius = p("scan_context.max_radius", float{}),
        .min_height = p("scan_context.min_height", float{}),
        .max_height = p("scan_context.max_height", float{}),
        .base_height = p("scan_context.base_height", float{}),
    };
}

auto read_frontend(const util::quick_paramtetr_reader& p) -> FrontendConfig {
    auto frontend = FrontendConfig{
        .type = p("frontend.type", std::string{"point_lio"}),
        .pointcloud_topic = p("frontend.pointcloud_topic", std::string{}),
        .odometry_topic = p("frontend.odometry_topic", std::string{}),
        .pose_source = FrontendConfig::PoseSource::TF,
        .reset_service = p("frontend.reset_service", std::string{}),
        .reset_timeout = p("frontend.reset_timeout", 3.0),
    };

    const auto pose_source = p("frontend.pose_source", std::string{"tf"});
    if (pose_source == "odometry") {
        frontend.pose_source = FrontendConfig::PoseSource::ODOMETRY;
    } else if (pose_source != "tf") {
        throw std::invalid_argument{std::format(
            "frontend.pose_source must be \"tf\" or \"odometry\", got \"{}\"", pose_source)};
    }

    if (frontend.pointcloud_topic.empty()) {
        throw std::invalid_argument{"frontend.pointcloud_topic must not be empty"};
    }
    if (frontend.pose_source == FrontendConfig::PoseSource::ODOMETRY
        && frontend.odometry_topic.empty()) {
        throw std::invalid_argument{"frontend.pose_source=odometry requires frontend.odometry_topic"};
    }
    return frontend;
}

} // namespace

auto load_node_config(rclcpp::Node& node) -> NodeConfig {
    const auto p = util::quick_paramtetr_reader{node};
    const auto scan_context = read_scan_context(p);

    const auto translation_drift_per_meter = p("filter.drift.translation_per_meter", double{});
    const auto rotation_drift_per_meter = p("filter.drift.rotation_per_meter", double{}) * kDegToRad;
    const auto rotation_drift_per_radian =
        p("filter.drift.rotation_per_radian", double{}) * kDegToRad;

    auto config = NodeConfig{};
    config.world_frame = p("frames.world", std::string{});
    config.odom_frame = p("frames.odom", std::string{});
    config.base_frame = p("frames.base", std::string{});

    config.frontend = read_frontend(p);
    config.debug = {
        .publish_registration_clouds = p("debug.publish_registration_clouds", false),
        .period = p("debug.period", 1.0),
    };
    config.use_prior_map = p("use_prior_map", bool{});
    config.map_path = p("map_path", std::string{});

    config.collect_duration = p("relocalization.collect_duration", double{});
    config.max_recovery_failures = p("relocalization.max_recovery_failures", int{});
    config.tracking_period = p("tracking.period", double{});
    config.tracking_window = p("tracking.window_duration", double{});
    config.max_tracking_failures = p("tracking.max_failures", int{});
    config.keyframe_window = p("loop_closure.keyframe.window_duration", double{});
    config.max_loop_relocalization_attempts = p("loop_closure.relocalization_attempts", int{});

    config.output_period = p("output.period", double{});
    config.output_stamp_offset = p("output.stamp_offset", double{});
    config.state_period = p("output.state_period", 1.0);

    config.initial_world_from_odom_red =
        read_transform(p, "initial_world_to_odom.red.t", "initial_world_to_odom.red.q");
    config.initial_world_from_odom_blue =
        read_transform(p, "initial_world_to_odom.blue.t", "initial_world_to_odom.blue.q");

    config.relocalizer = {
        .registration = read_registration(p, "relocalization.registration"),
        .map_radius = p("relocalization.map_radius", double{}),
        .scan_angle = p("relocalization.scan_angle", int{}),
        .coarse_iterations = p("relocalization.coarse_iterations", int{}),
        .precise_iterations = p("relocalization.precise_iterations", int{}),
        .score_threshold = p("relocalization.score_threshold", double{}),
        .accept_score_threshold = p("relocalization.accept_score_threshold", double{}),
        .min_inlier_ratio = p("relocalization.min_inlier_ratio", double{}),
    };

    config.global_relocalizer = {
        .descriptor = scan_context,
        .grid_resolution = p("global_relocalization.grid_resolution", float{}),
        .hint_radius = p("global_relocalization.hint_radius", float{}),
        .candidates = static_cast<std::size_t>(p("global_relocalization.candidates", int{})),
    };

    config.tracker = {
        .registration = read_registration(p, "tracking.registration"),
        .iterations = p("tracking.iterations", int{}),
        .min_points = static_cast<std::size_t>(p("tracking.min_points", int{})),
        .min_inlier_ratio = p("tracking.min_inlier_ratio", double{}),
        .max_fitness = p("tracking.max_fitness", double{}),
        .effective_points = p("tracking.effective_points", double{}),
    };

    config.drift_filter = {
        .initial_rotation_sigma = p("filter.initial_sigma.rotation", double{}) * kDegToRad,
        .initial_translation_sigma = p("filter.initial_sigma.translation", double{}),
        .translation_drift_per_meter = translation_drift_per_meter,
        .rotation_drift_per_meter = rotation_drift_per_meter,
        .rotation_drift_per_radian = rotation_drift_per_radian,
        .max_observation_sigma = p("filter.max_observation_sigma", double{}),
        .max_rotation_sigma = p("filter.max_rotation_sigma", 0.0) * kDegToRad,
        .chi2_thresholds = p("filter.chi2_thresholds", std::vector<double>{}),
    };

    config.keyframe_graph = {
        .registration = read_registration(p, "loop_closure.registration"),
        .descriptor = scan_context,
        .keyframe_distance = p("loop_closure.keyframe.distance", double{}),
        .keyframe_angle = p("loop_closure.keyframe.angle", double{}) * kDegToRad,
        .keyframe_voxel = p("loop_closure.keyframe.voxel", float{}),
        .min_index_gap = static_cast<std::size_t>(p("loop_closure.min_index_gap", int{})),
        .search_radius = p("loop_closure.search_radius", double{}),
        .relocalization_radius = p("loop_closure.relocalization_radius", double{}),
        .max_descriptor_distance = p("loop_closure.max_descriptor_distance", float{}),
        .verify_candidates = static_cast<std::size_t>(p("loop_closure.verify_candidates", int{})),
        .registration_iterations = p("loop_closure.iterations", int{}),
        .max_fitness = p("loop_closure.max_fitness", double{}),
        .min_inlier_ratio = p("loop_closure.min_inlier_ratio", double{}),
        .optimization_iterations = p("loop_closure.optimization_iterations", int{}),
        .dcs_threshold = p("loop_closure.dcs_threshold", double{}),
        .translation_drift_per_meter = translation_drift_per_meter,
        .rotation_drift_per_meter = rotation_drift_per_meter,
        .rotation_drift_per_radian = rotation_drift_per_radian,
        .min_translation_sigma = p("loop_closure.min_odometry_sigma.translation", double{}),
        .min_rotation_sigma = p("loop_closure.min_odometry_sigma.rotation", double{}) * kDegToRad,
        .loop_rotation_sigma = p("loop_closure.loop_sigma.rotation", double{}) * kDegToRad,
        .loop_translation_sigma = p("loop_closure.loop_sigma.translation", double{}),
        .bridge_rotation_sigma = p("loop_closure.bridge_sigma.rotation", double{}) * kDegToRad,
        .bridge_translation_sigma = p("loop_closure.bridge_sigma.translation", double{}),
    };

    config.divergence_monitor = {
        .max_speed = p("odometry.max_speed", double{}),
        .max_vertical_speed = p("odometry.max_vertical_speed", double{}),
        .min_dt = p("odometry.min_dt", double{}),
        .min_violations = p("odometry.min_violations", int{}),
        .stream_timeout = p("odometry.stream_timeout", 1.0),
    };

    config.smoother = {
        .max_translation_rate = p("output.max_translation_rate", float{}),
        .max_rotation_rate = p("output.max_rotation_rate", float{}) * kDegToRadF,
    };

    return config;
}

} // namespace rmcs::app
