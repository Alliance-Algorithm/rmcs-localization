#pragma once

#include "util/parameter.hh"

#include <Eigen/Core>
#include <rclcpp/node.hpp>

#include <cmath>
#include <format>
#include <optional>
#include <string>

namespace rmcs {

// 前端发散检测：Point-LIO 发散时位姿会以远超底盘能力的速度飘走，由相邻里程计位置差分判定
// 前端重置后原点会跳变，需在重新定位成功后调用 reset，清除旧的参考位置与发散标记
class DivergenceMonitor {
public:
    auto initialize(rclcpp::Node& node) -> void {
        auto p = util::quick_paramtetr_reader{node};
        max_speed = p("odometry.max_speed", double{});
        max_vertical_speed = p("odometry.max_vertical_speed", double{});
    }

    auto push(double stamp, const Eigen::Vector3d& position) -> void {
        if (latest && stamp > latest->stamp && !divergence) {
            const auto velocity =
                Eigen::Vector3d{(position - latest->position) / (stamp - latest->stamp)};
            const auto speed = velocity.head<2>().norm();
            if (speed > max_speed || std::abs(velocity.z()) > max_vertical_speed) {
                divergence = std::format(
                    "odometry velocity ({:.2f}, {:.2f}, {:.2f}) m/s exceeds limit", velocity.x(),
                    velocity.y(), velocity.z());
            }
        }
        latest = Sample{stamp, position};
    }

    auto reset() -> void {
        latest.reset();
        divergence.reset();
    }

    // 发散时返回原因，直到 reset 前保持
    auto diverged() const -> const std::optional<std::string>& { return divergence; }

private:
    struct Sample {
        double stamp;
        Eigen::Vector3d position;
    };

    double max_speed{};
    double max_vertical_speed{};
    std::optional<Sample> latest;
    std::optional<std::string> divergence;
};

} // namespace rmcs
