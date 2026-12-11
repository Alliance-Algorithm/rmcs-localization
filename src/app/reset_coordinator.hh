#pragma once

#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <chrono>
#include <cstdint>
#include <functional>
#include <string>

namespace rmcs::app {

// 前端重置协调：通过 std_srvs/Trigger 请求前端（Point-LIO 等）以当前位置为原点重新初始化
// - 请求超时或被拒绝后自动重试
// - 应答到达时代次已推进（期间有新的触发或重定位）则丢弃
// - 接受后回调 on_accepted，由调用方隔离旧 odom 系的数据
// 所有方法与回调都在 executor 线程中执行
class ResetCoordinator {
public:
    using GenerationGetter = std::function<std::uint64_t()>;
    using AcceptedHandler = std::function<void()>;

    // service 为空表示前端不支持重置，available() 返回 false
    ResetCoordinator(
        rclcpp::Node& node, const std::string& service, double timeout,
        GenerationGetter generation, AcceptedHandler on_accepted);

    // 进入重置流程时调用，清除上一轮的状态
    auto begin() -> void;

    // 周期调用：未发出请求或请求超时时（重新）发送
    auto spin_once() -> void;

    // 本轮重置已被前端接受
    auto done() const -> bool { return done_; }

    auto available() const -> bool { return client != nullptr; }

private:
    auto send() -> void;

    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr client;
    std::string service;
    std::chrono::steady_clock::duration timeout;
    GenerationGetter generation;
    AcceptedHandler on_accepted;

    std::uint64_t round = 0; // begin() 时推进，丢弃上一轮迟到的应答
    bool pending = false;
    bool done_ = false;
    std::chrono::steady_clock::time_point sent_time{};
};

} // namespace rmcs::app
