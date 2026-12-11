#include "app/trigger_service.hh"
#include "util/logger.hh"
#include "util/service.hh"
#include "util/string.hh"

#include <chrono>
#include <format>

namespace rmcs::app {

namespace {

using log = util::Log<[] { return "rmcs_localization"; }>;

constexpr auto encode(TriggerService::Mode mode) -> int {
    return mode == TriggerService::Mode::RED ? 1 : 2;
}

} // namespace

TriggerService::TriggerService(rclcpp::Node& node) {
    service = node.create_service<rmcs_localization::srv::Relocalize>(
        "~/relocalize",
        [this](
            const std::shared_ptr<rmcs_localization::srv::Relocalize::Request>& request,
            const std::shared_ptr<rmcs_localization::srv::Relocalize::Response>& response) {
            const auto mode = parse(request->mode);
            if (!mode) {
                response->accepted = false;
                response->message =
                    std::format("unknown mode \"{}\", expected \"red\" or \"blue\"", request->mode);
                log::warn("relocalize service: %s", response->message.c_str());
                return;
            }
            submit(*mode);
            response->accepted = true;
            response->message = std::format("{} relocalization queued", name(*mode));
        });

    fifo_thread = std::thread{[this] {
        auto fifo = util::make_service<"relocalize">(
            util::make_action<"trigger">([this](std::string_view data) {
                if (const auto mode = parse(data)) {
                    submit(*mode);
                } else {
                    log::warn(
                        "unknown relocalize trigger: %.*s", static_cast<int>(data.size()),
                        data.data());
                }
            }));
        log::info("relocalize trigger fifo at /tmp/rmcs-localization/relocalize/");
        while (!stop.load(std::memory_order_relaxed)) {
            fifo.spin_once();
            std::this_thread::sleep_for(std::chrono::milliseconds{100});
        }
    }};
}

TriggerService::~TriggerService() {
    stop.store(true, std::memory_order_relaxed);
    if (fifo_thread.joinable()) {
        fifo_thread.join();
    }
}

auto TriggerService::take() -> std::optional<Mode> {
    switch (request.exchange(kNone, std::memory_order_relaxed)) {
        case encode(Mode::RED):
            return Mode::RED;
        case encode(Mode::BLUE):
            return Mode::BLUE;
        default:
            return std::nullopt;
    }
}

auto TriggerService::parse(std::string_view text) -> std::optional<Mode> {
    text = util::trim(text);
    if (util::ascii_iequals(text, "red")) {
        return Mode::RED;
    }
    if (util::ascii_iequals(text, "blue")) {
        return Mode::BLUE;
    }
    return std::nullopt;
}

auto TriggerService::name(Mode mode) -> const char* { return mode == Mode::RED ? "red" : "blue"; }

auto TriggerService::submit(Mode mode) -> void {
    request.store(encode(mode), std::memory_order_relaxed);
}

} // namespace rmcs::app
