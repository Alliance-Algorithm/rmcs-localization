#pragma once

#include <cstdint>
#include <string>

namespace rmcs {

// 5 态定位健康模型（借鉴 z-localization LocalizationStateMachine）：
// - WAITING：尚未完成首次定位（不发布 TF）
// - NORMAL：正常跟踪，输出可信 TF
// - OBS_DEGRADED：出现观测冲突但未达阈值，输出仍可信
// - SUSPECT：连续冲突达阈值，冻结 TF 并发起局部恢复
// - LOST：前端发散/断流或恢复失败超限，冻结 TF 并触发前端重置与全局重定位
enum class HealthStatus {
    WAITING,
    NORMAL,
    OBS_DEGRADED,
    SUSPECT,
    LOST,
};

struct HealthSnapshot {
    HealthStatus status = HealthStatus::WAITING;
    std::uint64_t generation = 0;
    int consecutive_conflicts = 0;
    std::string reason = "waiting for initial relocalization";
};

class HealthStateMachine {
public:
    static auto status_name(HealthStatus status) -> const char* {
        switch (status) {
            case HealthStatus::WAITING:
                return "WAITING";
            case HealthStatus::NORMAL:
                return "NORMAL";
            case HealthStatus::OBS_DEGRADED:
                return "OBS_DEGRADED";
            case HealthStatus::SUSPECT:
                return "SUSPECT";
            case HealthStatus::LOST:
                return "LOST";
        }
        return "UNKNOWN";
    }

    static auto pose_trusted(HealthStatus status) -> bool {
        return status == HealthStatus::NORMAL || status == HealthStatus::OBS_DEGRADED;
    }

    static auto tf_frozen(HealthStatus status) -> bool {
        return status == HealthStatus::SUSPECT || status == HealthStatus::LOST;
    }

    auto status() const -> HealthStatus { return status_; }
    auto generation() const -> std::uint64_t { return generation_; }
    auto consecutive_conflicts() const -> int { return consecutive_conflicts_; }
    auto pose_trusted() const -> bool { return pose_trusted(status_); }
    auto tf_frozen() const -> bool { return tf_frozen(status_); }

    auto snapshot() const -> HealthSnapshot {
        return {
            .status = status_,
            .generation = generation_,
            .consecutive_conflicts = consecutive_conflicts_,
            .reason = reason_,
        };
    }

    auto advance_generation() -> std::uint64_t { return ++generation_; }

    auto on_relocalization_succeeded(std::string reason = "relocalization succeeded") -> void {
        ++generation_;
        consecutive_conflicts_ = 0;
        status_ = HealthStatus::NORMAL;
        reason_ = std::move(reason);
    }

    auto on_tracking_accepted() -> void {
        consecutive_conflicts_ = 0;
        status_ = HealthStatus::NORMAL;
        reason_ = "tracking normal";
    }

    // 返回是否刚刚跃迁到 SUSPECT（调用方据此发起局部恢复）
    auto on_tracking_conflict(std::string reason, int conflicts_before_suspect) -> bool {
        ++consecutive_conflicts_;
        reason_ = std::move(reason);
        if (conflicts_before_suspect > 0 && consecutive_conflicts_ >= conflicts_before_suspect) {
            ++generation_;
            status_ = HealthStatus::SUSPECT;
            return true;
        }
        if (status_ == HealthStatus::NORMAL) {
            status_ = HealthStatus::OBS_DEGRADED;
        }
        return false;
    }

    auto on_fault(std::string reason) -> void {
        ++generation_;
        consecutive_conflicts_ = 0;
        status_ = HealthStatus::LOST;
        reason_ = std::move(reason);
    }

private:
    HealthStatus status_ = HealthStatus::WAITING;
    std::uint64_t generation_ = 0;
    int consecutive_conflicts_ = 0;
    std::string reason_ = "waiting for initial relocalization";
};

} // namespace rmcs
