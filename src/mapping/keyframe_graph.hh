#pragma once

#include "common/lie.hh"
#include "mapping/loop_consistency.hh"
#include "registration/registration.hh"
#include "registration/scan_context.hh"

#include <Eigen/Geometry>

#include <cstddef>
#include <expected>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace rmcs {

// 无图模式的关键帧位姿图：节点为关键帧在 world 中的位姿，边为里程计相对运动与回环
// - 关键帧位于 level 系：原点在 base_link，z 轴与重力对齐，保证 Scan Context 的高度基准一致
// - 回环：在估计位置附近的历史关键帧中按描述子检索，配准验证后加入图中，全图 Gauss-Newton 优化
// - 首个关键帧固定，定义 world 系
class KeyframeGraph {
public:
    using PointCloud = Registration::PointCloud;

    // 角度单位均为 rad，距离单位均为 m
    struct Config {
        Registration::Config registration;
        ScanContext::Config descriptor{};
        double keyframe_distance{1.0};
        double keyframe_angle{0.5};
        float keyframe_voxel{0.2f};
        std::size_t min_index_gap{10};
        double search_radius{5.0};
        double relocalization_radius{8.0};
        float max_descriptor_distance{0.4f};
        std::size_t verify_candidates{5};
        int registration_iterations{30};
        double max_fitness{0.05};
        double min_inlier_ratio{0.5};
        int optimization_iterations{20};
        double dcs_threshold{16.81};
        double translation_drift_per_meter{0.02};
        double rotation_drift_per_meter{};
        double rotation_drift_per_radian{};
        double min_translation_sigma{0.02};
        double min_rotation_sigma{};
        double loop_rotation_sigma{};
        double loop_translation_sigma{0.05};
        double bridge_rotation_sigma{};
        double bridge_translation_sigma{1.0};
        LoopConsistencyChecker::Config loop_consistency{};
    };

    struct Update {
        Eigen::Isometry3f world_from_odom;
        std::optional<std::size_t> loop; // 与新关键帧形成回环的历史关键帧
    };

    auto initialize(const Config& config) -> void;

    auto size() const -> std::size_t { return keyframes.size(); }

    // 清空图，下一个关键帧以该 world -> odom 作为固定锚点
    auto reset(const Eigen::Isometry3f& world_from_odom) -> void;

    auto needs_keyframe(const Eigen::Isometry3f& odom_from_base) const -> bool;

    // scan 位于 odom 系，与上一关键帧属于同一个 odom 系
    auto add_keyframe(const PointCloud& scan, const Eigen::Isometry3f& odom_from_base) -> Update;

    // Point-LIO 重置后新 odom 系与图断开：在 hint 附近的历史关键帧中找回环，成功后以回环约束接入
    auto relocalize(
        const PointCloud& scan, const Eigen::Isometry3f& odom_from_base,
        const Eigen::Vector3f& hint) -> std::expected<Update, std::string>;

    // 附近没有可回环的历史关键帧时，以近似的 world -> odom 接续新 odom 系
    // 与上一关键帧之间只加一条弱约束，之后回到走过的地方时由回环修正
    auto bridge(
        const PointCloud& scan, const Eigen::Isometry3f& odom_from_base,
        const Eigen::Isometry3f& estimate) -> Update;

private:
    struct Keyframe {
        Eigen::Isometry3d world_from_level;
        Eigen::Isometry3d odom_from_level;
        std::shared_ptr<PointCloud> cloud;
        ScanContext::Descriptor descriptor;
        lie::Matrix6 covariance; // 相对上一关键帧位姿的协方差，首个关键帧为零
    };

    struct Edge {
        std::size_t from;
        std::size_t to;
        Eigen::Isometry3d from_to;
        lie::Matrix6 information;
        // 回环边的 DCS 检验信息矩阵：回环噪声叠加两端之间里程计链的累积协方差
        // 只用残差本身的信息矩阵会把累积漂移较大的正确回环也当成外点
        std::optional<lie::Matrix6> gate;
    };

    struct Loop {
        std::size_t index;
        Eigen::Isometry3d from_to; // 历史关键帧 -> 当前关键帧
    };

    auto make_keyframe(const PointCloud& scan, const Eigen::Isometry3f& odom_from_base) const
        -> Keyframe;

    // 在下标 [0, end) 且水平距离 center 不超过 radius 的关键帧中检索回环
    // estimate 为当前关键帧的估计位姿，作为配准初值；缺省时只用描述子给出的 yaw
    auto find_loop(
        const Keyframe& current, std::size_t end, const Eigen::Vector3d& center, double radius,
        const std::optional<Eigen::Isometry3d>& estimate) -> std::optional<Loop>;

    // predicted 为加入回环前图对两端相对位姿的预测协方差
    auto add_loop(const Loop& loop, std::size_t index, const lie::Matrix6& predicted) -> void;

    // 关键帧 from -> to 沿里程计链传播到 to 处的相对位姿协方差
    auto chain_covariance(std::size_t from, std::size_t to) const -> lie::Matrix6;

    auto odometry_covariance(const Eigen::Isometry3d& motion) const -> lie::Matrix6;
    auto optimize() -> void;
    auto latest_world_from_odom() const -> Eigen::Isometry3f;

    Registration registration;
    ScanContext::Config descriptor_config{};
    LoopConsistencyChecker consistency_checker;

    double keyframe_distance{};
    double keyframe_angle{};
    float keyframe_voxel{};
    std::size_t min_index_gap{};
    double search_radius{};
    double relocalization_radius{};
    float max_descriptor_distance{};
    std::size_t verify_candidates{};
    int registration_iterations{};
    double max_fitness{};
    double min_inlier_ratio{};
    int optimization_iterations{};
    double dcs_threshold{};

    double translation_drift_per_meter{};
    double rotation_drift_per_meter{};
    double rotation_drift_per_radian{};
    double min_translation_sigma{};
    double min_rotation_sigma{};
    lie::Matrix6 loop_covariance{lie::Matrix6::Identity()};
    lie::Matrix6 bridge_covariance{lie::Matrix6::Identity()};

    Eigen::Isometry3d anchor_world_from_odom{Eigen::Isometry3d::Identity()};
    std::vector<Keyframe> keyframes;
    std::vector<Edge> edges;
};

} // namespace rmcs
