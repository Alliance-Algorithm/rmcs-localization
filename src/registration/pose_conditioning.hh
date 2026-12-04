#pragma once

#include "common/lie.hh"

#include <Eigen/Core>

#include <array>
#include <string>

namespace rmcs {

// 6-DOF 位姿 Hessian 的谱与 Schur 补可观测性分析（切空间顺序 [rx, ry, rz, tx, ty, tz]）
struct PoseHessianAnalysis {
    bool valid = false;
    std::string invalid_reason{};
    int observable_rank = 0; // 块尺度平衡后的有效数值秩 [0, 6]
    Eigen::Vector3d rotation_spectrum = Eigen::Vector3d::Zero();
    Eigen::Vector3d translation_spectrum = Eigen::Vector3d::Zero();
    double rotation_condition = std::numeric_limits<double>::infinity();
    double translation_condition = std::numeric_limits<double>::infinity();
    std::array<bool, 6> weak_directions{true, true, true, true, true, true};
};

// 分析旋转与平移块（经各向同性块尺度平衡 + Schur 补）的可观测性
auto analyze_pose_hessian(const lie::Matrix6& hessian, double condition_limit = 100.0)
    -> PoseHessianAnalysis;

} // namespace rmcs
