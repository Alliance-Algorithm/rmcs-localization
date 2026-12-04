#pragma once

#include "localization/prior_map.hh"
#include "registration/registration.hh"

#include <Eigen/Geometry>

#include <expected>
#include <optional>
#include <string>

namespace rmcs {

// 全局重定位：在初值附近裁剪先验地图，绕机器人位置做 yaw 粗搜后精配准
// 用于开局触发的重定位，以及跟踪丢失后的恢复
class Relocalizer {
public:
    using PointCloud = Registration::PointCloud;

    struct Config {
        Registration::Config registration;
        double map_radius{25.0};
        int scan_angle{15};
        int coarse_iterations{50};
        int precise_iterations{500};
        double score_threshold{0.01};
        double accept_score_threshold{0.1};
        double min_inlier_ratio{0.5};
        double max_condition_number{100.0};
        bool require_full_rank{true};
    };

    auto initialize(const Config& config) -> void;

    // scan 位于 odom 系，odom_position 为机器人在 odom 系下的位置（yaw 粗搜的旋转中心）
    // 成功时返回 world -> odom，失败时返回原因
    auto relocalize(
        const PriorMap& map, const PointCloud& scan, const Eigen::Isometry3f& guess,
        const Eigen::Vector3f& odom_position) -> std::expected<Registration::Result, std::string>;

    // 初值已包含可信的 yaw（如 Scan Context 候选），只做精配准与验收
    auto refine(
        const PriorMap& map, const PointCloud& scan, const Eigen::Isometry3f& guess,
        const Eigen::Vector3f& odom_position) -> std::expected<Registration::Result, std::string>;

    // 最近一次重定位使用的局部地图，仅用于调试可视化
    auto local_map() const -> const std::shared_ptr<PointCloud>& { return latest_local_map; }

private:
    auto ensure_local_map(const PriorMap& map, const Eigen::Vector3f& center) -> bool;
    auto accept(const Registration::Result& result) const
        -> std::expected<Registration::Result, std::string>;

    Registration registration;
    std::shared_ptr<PointCloud> latest_local_map = std::make_shared<PointCloud>();
    const PriorMap* cached_map = nullptr;
    std::optional<Eigen::Vector3f> cached_center;

    double map_radius{};
    int scan_angle{};
    int coarse_iterations{};
    int precise_iterations{};
    double score_threshold{};
    double accept_score_threshold{};
    double min_inlier_ratio{};
    double max_condition_number{100.0};
    bool require_full_rank{true};
};

} // namespace rmcs
