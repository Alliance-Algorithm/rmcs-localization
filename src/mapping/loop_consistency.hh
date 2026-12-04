#pragma once

#include <Eigen/Geometry>

#include <cmath>
#include <cstddef>
#include <deque>
#include <numbers>

namespace rmcs {

// 回环几何与成对一致性检验（借鉴 z-localization loop_consistency）：
// 1. 单边重力/高度校验：level 系下 z 差与 roll/pitch 残差不得超限
// 2. 成对一致性检验（PCM 轻量版）：新回环需与近期历史回环在里程计闭环下几何自洽，防对称赛场偶发误回环
class LoopConsistencyChecker {
public:
    struct Config {
        double max_z_diff{0.5};                                   // m
        double max_roll_pitch{10.0 * std::numbers::pi / 180.0};   // rad
        double pcm_translation_threshold{0.5};                    // m
        double pcm_rotation_threshold{10.0 * std::numbers::pi / 180.0}; // rad
        std::size_t min_consistent_pairs{0}; // 0 表示仅做单边几何校验，>=1 要求至少 N 个一致历史候选
        std::size_t history_size{12};
    };

    struct CandidateRecord {
        std::size_t from_index;
        std::size_t to_index;
        Eigen::Isometry3d from_pose; // 里程计/当前图估计位姿
        Eigen::Isometry3d to_pose;
        Eigen::Isometry3d measured_from_to; // 配准测得的 from -> to
    };

    LoopConsistencyChecker() = default;
    explicit LoopConsistencyChecker(Config config)
        : config_{config} {}

    auto reconfigure(Config config) -> void {
        config_ = config;
        history_.clear();
    }

    auto clear() -> void { history_.clear(); }

    // 检查重力对齐 level 系下的单边几何合理性
    auto validate_geometry(const Eigen::Isometry3d& measured_from_to) const -> bool {
        if (!measured_from_to.matrix().allFinite()) {
            return false;
        }
        if (config_.max_z_diff > 0.0
            && std::abs(measured_from_to.translation().z()) > config_.max_z_diff) {
            return false;
        }
        if (config_.max_roll_pitch > 0.0) {
            const Eigen::Matrix3d& R = measured_from_to.linear();
            const double roll = std::abs(std::atan2(R(2, 1), R(2, 2)));
            const double pitch = std::abs(std::atan2(-R(2, 0), std::hypot(R(2, 1), R(2, 2))));
            if (std::max(roll, pitch) > config_.max_roll_pitch) {
                return false;
            }
        }
        return true;
    }

    // 检查两条回环候选在闭环下的成对几何一致性
    auto pairwise_consistent(const CandidateRecord& a, const CandidateRecord& b) const -> bool {
        // 闭环：from_a -> from_b -> to_b -> to_a -> from_a
        const Eigen::Isometry3d odom_from_a_to_b = a.from_pose.inverse() * b.from_pose;
        const Eigen::Isometry3d odom_to_b_to_a = b.to_pose.inverse() * a.to_pose;
        const Eigen::Isometry3d cycle =
            a.measured_from_to.inverse() * odom_from_a_to_b * b.measured_from_to * odom_to_b_to_a;

        const double trans_err = cycle.translation().norm();
        const double rot_err = Eigen::AngleAxisd{cycle.linear()}.angle();
        return trans_err <= config_.pcm_translation_threshold
            && rot_err <= config_.pcm_rotation_threshold;
    }

    // 记录候选并判断其是否通过单边几何 + 成对一致性检验
    auto accept(const CandidateRecord& candidate) -> bool {
        if (!validate_geometry(candidate.measured_from_to)) {
            return false;
        }

        std::size_t consistent_count = 0;
        for (const auto& prev : history_) {
            if (pairwise_consistent(candidate, prev)) {
                ++consistent_count;
            }
        }

        history_.push_back(candidate);
        while (history_.size() > config_.history_size) {
            history_.pop_front();
        }
        return consistent_count >= config_.min_consistent_pairs;
    }

private:
    Config config_{};
    std::deque<CandidateRecord> history_;
};

} // namespace rmcs
