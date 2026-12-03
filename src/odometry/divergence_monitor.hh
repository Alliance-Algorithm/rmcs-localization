#pragma once

#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <format>
#include <optional>
#include <string>

namespace rmcs {

// 前端发散检测：Point-LIO 发散时位姿会以远超底盘能力的速度飘走，由相邻里程计位置差分判定
// 前端重置后原点会跳变，需在重新定位成功后调用 reset，清除旧的参考位置与发散标记
class DivergenceMonitor {
public:
    struct Config {
        double max_speed{5.0};
        double max_vertical_speed{2.0};
        double min_dt{0.02};
        int min_violations{3};
    };

    auto initialize(const Config& config) -> void {
        max_speed = config.max_speed;
        max_vertical_speed = config.max_vertical_speed;
        min_dt = config.min_dt;
        min_violations = std::max(1, config.min_violations);
    }

    auto push(double stamp, const Eigen::Vector3d& position) -> void {
        if (!latest) {
            latest = Sample{stamp, position};
            return;
        }
        const auto dt = stamp - latest->stamp;
        if (dt <= 0.0 || dt < min_dt) {
            return;
        }

        if (!divergence) {
            const auto velocity = Eigen::Vector3d{(position - latest->position) / dt};
            const auto speed = velocity.head<2>().norm();
            if (speed > max_speed || std::abs(velocity.z()) > max_vertical_speed) {
                if (++violations >= min_violations) {
                    divergence = std::format(
                        "odometry velocity ({:.2f}, {:.2f}, {:.2f}) m/s exceeds limit ({} times)",
                        velocity.x(), velocity.y(), velocity.z(), violations);
                }
            } else {
                violations = 0;
            }
        }
        latest = Sample{stamp, position};
    }

    auto reset() -> void {
        latest.reset();
        divergence.reset();
        violations = 0;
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
    double min_dt{};
    int min_violations{1};
    int violations{};
    std::optional<Sample> latest;
    std::optional<std::string> divergence;
};

} // namespace rmcs
