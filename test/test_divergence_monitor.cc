#include "odometry/divergence_monitor.hh"

#include <gtest/gtest.h>

namespace {

using namespace rmcs;

auto make_config() -> DivergenceMonitor::Config {
    return {
        .max_speed = 5.0,
        .max_vertical_speed = 2.0,
        .min_dt = 0.02,
        .min_violations = 3,
    };
}

TEST(DivergenceMonitorTest, NormalMotionDoesNotTrigger) {
    DivergenceMonitor monitor;
    monitor.initialize(make_config());

    for (int i = 0; i < 10; ++i) {
        monitor.push(i * 0.1, Eigen::Vector3d{i * 0.2, 0.0, 0.0}); // 2 m/s
    }
    EXPECT_FALSE(monitor.diverged().has_value());
}

TEST(DivergenceMonitorTest, SingleSpikeDoesNotTrigger) {
    DivergenceMonitor monitor;
    monitor.initialize(make_config());

    monitor.push(0.0, Eigen::Vector3d{0.0, 0.0, 0.0});
    monitor.push(0.1, Eigen::Vector3d{1.0, 0.0, 0.0}); // 10 m/s spike (1/3)
    monitor.push(0.2, Eigen::Vector3d{1.1, 0.0, 0.0}); // 1 m/s resets counter
    EXPECT_FALSE(monitor.diverged().has_value());
}

TEST(DivergenceMonitorTest, ConsecutiveViolationsTriggerAndResetClears) {
    DivergenceMonitor monitor;
    monitor.initialize(make_config());

    monitor.push(0.0, Eigen::Vector3d{0.0, 0.0, 0.0});
    monitor.push(0.1, Eigen::Vector3d{1.0, 0.0, 0.0}); // 10 m/s
    monitor.push(0.2, Eigen::Vector3d{2.0, 0.0, 0.0}); // 10 m/s
    EXPECT_FALSE(monitor.diverged().has_value());
    monitor.push(0.3, Eigen::Vector3d{3.0, 0.0, 0.0}); // 10 m/s -> 3rd violation
    EXPECT_TRUE(monitor.diverged().has_value());

    monitor.reset();
    EXPECT_FALSE(monitor.diverged().has_value());
}

TEST(DivergenceMonitorTest, VerticalSpeedTriggers) {
    DivergenceMonitor monitor;
    monitor.initialize(make_config());

    monitor.push(0.0, Eigen::Vector3d{0.0, 0.0, 0.0});
    monitor.push(0.1, Eigen::Vector3d{0.0, 0.0, 0.5});
    monitor.push(0.2, Eigen::Vector3d{0.0, 0.0, 1.0});
    monitor.push(0.3, Eigen::Vector3d{0.0, 0.0, 1.5});
    EXPECT_TRUE(monitor.diverged().has_value());
}

TEST(DivergenceMonitorTest, StreamTimeoutTriggersAfterFirstSample) {
    auto cfg = make_config();
    cfg.stream_timeout = 0.5;
    DivergenceMonitor monitor;
    monitor.initialize(cfg);

    const auto t0 = DivergenceMonitor::Clock::now();
    // 尚未收到任何帧时不报超时
    EXPECT_FALSE(monitor.check_timeout(t0 + std::chrono::seconds{5}).has_value());

    monitor.push(0.0, Eigen::Vector3d::Zero(), t0);
    EXPECT_FALSE(monitor.check_timeout(t0 + std::chrono::milliseconds{200}).has_value());
    EXPECT_TRUE(monitor.check_timeout(t0 + std::chrono::milliseconds{800}).has_value());

    monitor.reset();
    EXPECT_FALSE(monitor.diverged().has_value());
}

} // namespace
