#include "registration/pose_conditioning.hh"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <limits>

namespace rmcs {

namespace {

constexpr double kRoundoff = 64.0 * std::numeric_limits<double>::epsilon();

auto pseudo_inverse(const Eigen::Matrix3d& matrix) -> Eigen::Matrix3d {
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver{0.5 * (matrix + matrix.transpose())};
    if (solver.info() != Eigen::Success || !solver.eigenvalues().allFinite()) {
        return Eigen::Matrix3d::Zero();
    }
    const double tolerance = kRoundoff * solver.eigenvalues().cwiseAbs().maxCoeff();
    Eigen::Vector3d inv = Eigen::Vector3d::Zero();
    for (int i = 0; i < 3; ++i) {
        if (solver.eigenvalues()(i) > tolerance) {
            inv(i) = 1.0 / solver.eigenvalues()(i);
        }
    }
    return solver.eigenvectors() * inv.asDiagonal() * solver.eigenvectors().transpose();
}

auto analyze_block(
    const Eigen::Matrix3d& schur, const Eigen::Matrix3d& original, double limit,
    Eigen::Vector3d& spectrum, std::array<bool, 6>& weak, int offset, double& condition) -> bool {
    const Eigen::Matrix3d sym = 0.5 * (schur + schur.transpose());
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver{sym};
    if (solver.info() != Eigen::Success || !solver.eigenvalues().allFinite()) {
        return false;
    }

    const double roundoff = kRoundoff * original.norm();
    if (solver.eigenvalues().minCoeff() < -8.0 * roundoff) {
        return false;
    }

    spectrum = solver.eigenvalues().cwiseMax(0.0);
    for (int i = 0; i < 3; ++i) {
        if (spectrum(i) <= roundoff) {
            spectrum(i) = 0.0;
        }
    }

    const double largest = spectrum.maxCoeff();
    condition =
        spectrum.minCoeff() > 0.0 ? largest / spectrum.minCoeff()
                                  : std::numeric_limits<double>::infinity();

    // 按轴对齐最强排列映射弱方向标记
    std::array<int, 3> order{0, 1, 2};
    std::array<int, 3> best = order;
    double best_score = -1.0;
    do {
        double score = 0.0;
        for (int axis = 0; axis < 3; ++axis) {
            score += std::abs(solver.eigenvectors()(axis, order[axis]));
        }
        if (score > best_score) {
            best = order;
            best_score = score;
        }
    } while (std::next_permutation(order.begin(), order.end()));

    for (int axis = 0; axis < 3; ++axis) {
        const double strength = largest > 0.0 ? spectrum(best[axis]) / largest : 0.0;
        weak[static_cast<std::size_t>(offset + axis)] = strength < (1.0 / limit);
    }
    return true;
}

} // namespace

auto analyze_pose_hessian(const lie::Matrix6& hessian, double condition_limit)
    -> PoseHessianAnalysis {
    PoseHessianAnalysis out;
    if (!hessian.allFinite()) {
        out.invalid_reason = "pose Hessian contains non-finite values";
        return out;
    }

    const double limit =
        (std::isfinite(condition_limit) && condition_limit > 1.0) ? condition_limit : 100.0;
    const lie::Matrix6 sym = 0.5 * (hessian + hessian.transpose());
    const double magnitude = sym.cwiseAbs().maxCoeff();
    if (magnitude == 0.0) {
        out.valid = true;
        return out;
    }

    // 对旋转块 (0..2) 与平移块 (3..5) 分别做各向同性尺度平衡，消除 rad / m 量纲差异
    lie::Matrix6 inv_sqrt = lie::Matrix6::Identity();
    for (const int offset : {0, 3}) {
        const double scale =
            std::max(sym.block<3, 3>(offset, offset).norm(), magnitude * kRoundoff);
        inv_sqrt.block<3, 3>(offset, offset) =
            (1.0 / std::sqrt(scale)) * Eigen::Matrix3d::Identity();
    }

    const lie::Matrix6 balanced = inv_sqrt * sym * inv_sqrt;
    const Eigen::SelfAdjointEigenSolver<lie::Matrix6> full{balanced};
    if (full.info() != Eigen::Success || !full.eigenvalues().allFinite()) {
        out.invalid_reason = "pose Hessian eigendecomposition failed";
        return out;
    }

    const double max_eig = full.eigenvalues().cwiseAbs().maxCoeff();
    const double tolerance = std::max(kRoundoff * max_eig, max_eig / (limit * 10.0));
    if (full.eigenvalues().minCoeff() < -8.0 * kRoundoff * max_eig) {
        out.invalid_reason = "pose Hessian is materially indefinite";
        return out;
    }

    for (int i = 0; i < 6; ++i) {
        if (full.eigenvalues()(i) > tolerance) {
            ++out.observable_rank;
        }
    }

    // 切空间顺序：[rx, ry, rz, tx, ty, tz]
    const Eigen::Matrix3d rr = sym.topLeftCorner<3, 3>();
    const Eigen::Matrix3d tt = sym.bottomRightCorner<3, 3>();
    const Eigen::Matrix3d rt = sym.topRightCorner<3, 3>();
    const Eigen::Matrix3d schur_r = rr - rt * pseudo_inverse(tt) * rt.transpose();
    const Eigen::Matrix3d schur_t = tt - rt.transpose() * pseudo_inverse(rr) * rt;

    if (!analyze_block(
            schur_r, rr, limit, out.rotation_spectrum, out.weak_directions, 0,
            out.rotation_condition)
        || !analyze_block(
            schur_t, tt, limit, out.translation_spectrum, out.weak_directions, 3,
            out.translation_condition)) {
        out.invalid_reason = "Schur complement block analysis failed";
        return out;
    }

    out.valid = true;
    return out;
}

} // namespace rmcs
