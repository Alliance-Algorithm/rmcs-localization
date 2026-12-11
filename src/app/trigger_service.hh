#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rmcs_localization/srv/relocalize.hpp>

#include <atomic>
#include <optional>
#include <string>
#include <string_view>
#include <thread>

namespace rmcs::app {

// 重定位触发入口，两种方式等价：
// - FIFO：导航端向 /tmp/rmcs-localization/relocalize/trigger 写入 "red"/"blue"（兼容现有导航端）
// - ROS 2 Service：~/relocalize（rmcs_localization/srv/Relocalize）
// 两者只写入原子请求槽，实际状态切换由 executor 线程通过 take() 在状态机中完成；
// 多次触发未被取走时只保留最后一次
class TriggerService {
public:
    enum class Mode { RED, BLUE };

    explicit TriggerService(rclcpp::Node& node);
    ~TriggerService();

    TriggerService(const TriggerService&) = delete;
    TriggerService& operator=(const TriggerService&) = delete;

    // 取走待处理的请求
    auto take() -> std::optional<Mode>;

    static auto parse(std::string_view text) -> std::optional<Mode>;
    static auto name(Mode mode) -> const char*;

private:
    auto submit(Mode mode) -> void;

    static constexpr int kNone = 0;
    std::atomic<int> request{kNone};

    rclcpp::Service<rmcs_localization::srv::Relocalize>::SharedPtr service;
    std::atomic<bool> stop{false};
    std::thread fifo_thread;
};

} // namespace rmcs::app
