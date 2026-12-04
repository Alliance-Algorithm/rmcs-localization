#pragma once

#include "registration/pose_conditioning.hh"
#include "registration/registration.hh"

#include <string>

namespace rmcs {

// 配准质量分级评估：区分局部跟踪可用（geometry_verified）与重定位锚点可用（anchor_valid）
struct RegistrationQuality {
    std::size_t points = 0;
    std::size_t inliers = 0;
    double inlier_ratio = 0.0;
    double fitness = std::numeric_limits<double>::infinity();
    PoseHessianAnalysis hessian;

    bool geometry_verified = false;
    bool anchor_valid = false; // 满秩 6-DOF 可观 + 几何验证通过
    std::string reason{};
};

struct RegistrationQualityThresholds {
    double min_inlier_ratio = 0.5;
    double max_fitness = 0.1;
    double max_condition_number = 100.0;
    bool require_full_rank_for_anchor = true;
};

auto evaluate_registration_quality(
    const Registration::Result& result, const RegistrationQualityThresholds& thresholds)
    -> RegistrationQuality;

} // namespace rmcs
