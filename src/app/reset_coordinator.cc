#include "app/reset_coordinator.hh"
#include "util/logger.hh"

namespace rmcs::app {

namespace {

using log = util::Log<[] { return "rmcs_localization"; }>;

} // namespace

ResetCoordinator::ResetCoordinator(
    rclcpp::Node& node, const std::string& service, double timeout, GenerationGetter generation,
    AcceptedHandler on_accepted)
    : service{service}
    , timeout{std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>{timeout})}
    , generation{std::move(generation)}
    , on_accepted{std::move(on_accepted)} {
    if (!service.empty()) {
        client = node.create_client<std_srvs::srv::Trigger>(service);
    }
}

auto ResetCoordinator::begin() -> void {
    ++round;
    pending = false;
    done_ = false;
    if (client) {
        client->prune_pending_requests();
    }
}

auto ResetCoordinator::spin_once() -> void {
    if (!client || done_) {
        return;
    }
    if (pending && std::chrono::steady_clock::now() - sent_time >= timeout) {
        log::warn("odometry reset request timed out, retrying");
        client->prune_pending_requests();
        pending = false;
    }
    if (!pending) {
        send();
    }
}

auto ResetCoordinator::send() -> void {
    if (!client->service_is_ready()) {
        return;
    }
    pending = true;
    sent_time = std::chrono::steady_clock::now();

    const auto request_round = round;
    const auto request_generation = generation();
    client->async_send_request(
        std::make_shared<std_srvs::srv::Trigger::Request>(),
        [this, request_round,
         request_generation](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
            if (request_round != round || request_generation != generation()) {
                log::warn("discarded stale odometry reset response");
                return;
            }
            pending = false;
            const auto response = future.get();
            if (!response || !response->success) {
                log::error(
                    "odometry reset rejected: %s",
                    response ? response->message.c_str() : "null response");
                return;
            }
            done_ = true;
            on_accepted();
        });
    log::info("odometry reset requested via %s", service.c_str());
}

} // namespace rmcs::app
