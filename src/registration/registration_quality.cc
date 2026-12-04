#include "registration/registration_quality.hh"

#include <cmath>
#include <format>

namespace rmcs {

auto evaluate_registration_quality(
    const Registration::Result& result, const RegistrationQualityThresholds& thresholds)
    -> RegistrationQuality {
    RegistrationQuality q;
    q.points = result.points;
    q.inliers = result.inliers;
    q.inlier_ratio =
        result.points > 0 ? static_cast<double>(result.inliers) / static_cast<double>(result.points)
                          : 0.0;
    q.fitness = result.fitness;

    if (result.points == 0) {
        q.reason = "empty scan after preprocessing";
        return q;
    }
    if (!result.transformation.matrix().allFinite() || !std::isfinite(result.fitness)) {
        q.reason = "non-finite registration result";
        return q;
    }
    if (q.inlier_ratio < thresholds.min_inlier_ratio) {
        q.reason = std::format(
            "inlier ratio {:.2f} below {:.2f}", q.inlier_ratio, thresholds.min_inlier_ratio);
        return q;
    }
    if (result.fitness > thresholds.max_fitness) {
        q.reason = std::format(
            "fitness {:.4f} exceeds accept threshold {:.4f}", result.fitness,
            thresholds.max_fitness);
        return q;
    }

    q.hessian = analyze_pose_hessian(result.hessian, thresholds.max_condition_number);
    if (!q.hessian.valid) {
        q.reason = q.hessian.invalid_reason;
        return q;
    }

    q.geometry_verified = true;
    if (thresholds.require_full_rank_for_anchor && q.hessian.observable_rank < 6) {
        q.reason = std::format(
            "degenerate registration: observable rank {} < 6", q.hessian.observable_rank);
        return q;
    }

    q.anchor_valid = true;
    return q;
}

} // namespace rmcs
