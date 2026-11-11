#pragma once

#include "util/parameter.hh"

#include <Eigen/Geometry>
#include <numbers>

namespace rmcs {

// 输出平滑：world -> odom 以限速方式逼近目标，避免 TF 跳变冲击 costmap 与控制器
class TransformSmoother {
public:
    auto initialize(rclcpp::Node& node) -> void {
        auto p = util::quick_paramtetr_reader{node};
        max_translation_rate = p("output.max_translation_rate", float{});
        max_rotation_rate =
            p("output.max_rotation_rate", float{}) / 180.0f * std::numbers::pi_v<float>;
    }

    // 直接跳到目标：重定位后旧的 world -> odom 已不可信，无需平滑过渡
    auto reset(const Eigen::Isometry3f& transform) -> void {
        current = transform;
        target = transform;
    }

    auto set_target(const Eigen::Isometry3f& transform) -> void { target = transform; }

    auto step(float dt) -> const Eigen::Isometry3f& {
        const auto translation = Eigen::Vector3f{current.translation()};
        const auto translation_error = Eigen::Vector3f{target.translation() - translation};
        const auto translation_ratio =
            limit_ratio(translation_error.norm(), max_translation_rate * dt);

        const auto rotation = Eigen::Quaternionf{current.rotation()};
        const auto target_rotation = Eigen::Quaternionf{target.rotation()};
        const auto rotation_ratio =
            limit_ratio(rotation.angularDistance(target_rotation), max_rotation_rate * dt);

        current = Eigen::Translation3f{translation + translation_error * translation_ratio}
                * rotation.slerp(rotation_ratio, target_rotation);
        return current;
    }

private:
    static auto limit_ratio(float error, float max_step) -> float {
        return error > max_step ? max_step / error : 1.0f;
    }

    float max_translation_rate{};
    float max_rotation_rate{};
    Eigen::Isometry3f current{Eigen::Isometry3f::Identity()};
    Eigen::Isometry3f target{Eigen::Isometry3f::Identity()};
};

} // namespace rmcs
