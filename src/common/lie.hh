#pragma once

#include <Eigen/Geometry>
#include <small_gicp/util/lie.hpp>

#include <cmath>

// SE(3) 工具：切空间顺序 [rx, ry, rz, tx, ty, tz]，扰动均为右乘 T * Exp(d)，与 small_gicp 一致
namespace rmcs::lie {

using Vector6 = Eigen::Matrix<double, 6, 1>;
using Matrix6 = Eigen::Matrix<double, 6, 6>;

inline auto exp(const Vector6& tangent) -> Eigen::Isometry3d {
    return small_gicp::se3_exp(tangent);
}

inline auto log(const Eigen::Isometry3d& transform) -> Vector6 {
    const auto angle_axis = Eigen::AngleAxisd{transform.linear()};
    const auto theta = angle_axis.angle();
    const auto omega = Eigen::Vector3d{theta * angle_axis.axis()};
    const auto skew = small_gicp::skew(omega);

    auto v_inverse = Eigen::Matrix3d{Eigen::Matrix3d::Identity() - 0.5 * skew};
    if (theta > 1e-6) {
        v_inverse += (1.0 - theta * std::sin(theta) / (2.0 * (1.0 - std::cos(theta))))
                   / (theta * theta) * skew * skew;
    }
    return (Vector6{} << omega, v_inverse * transform.translation()).finished();
}

// T * Exp(d) = Exp(Ad(T) * d) * T
inline auto adjoint(const Eigen::Isometry3d& transform) -> Matrix6 {
    const auto rotation = Eigen::Matrix3d{transform.linear()};
    auto result = Matrix6{Matrix6::Zero()};
    result.topLeftCorner<3, 3>() = rotation;
    result.bottomLeftCorner<3, 3>() = small_gicp::skew(transform.translation()) * rotation;
    result.bottomRightCorner<3, 3>() = rotation;
    return result;
}

// 李代数伴随 ad(d)，满足 [d, x] = ad(d) * x
inline auto ad(const Vector6& tangent) -> Matrix6 {
    const auto omega = small_gicp::skew(tangent.head<3>());
    auto result = Matrix6{Matrix6::Zero()};
    result.topLeftCorner<3, 3>() = omega;
    result.bottomLeftCorner<3, 3>() = small_gicp::skew(tangent.tail<3>());
    result.bottomRightCorner<3, 3>() = omega;
    return result;
}

// 右雅可比之逆的一阶近似：Log(Exp(e) * Exp(d)) ≈ e + Jr^-1(e) * d
inline auto right_jacobian_inverse(const Vector6& tangent) -> Matrix6 {
    return Matrix6::Identity() + 0.5 * ad(tangent);
}

// 只保留平移与航向：Point-LIO 初始化时 odom 系与重力对齐
template <typename Scalar>
auto level(const Eigen::Transform<Scalar, 3, Eigen::Isometry>& transform)
    -> Eigen::Transform<Scalar, 3, Eigen::Isometry> {
    const auto& rotation = transform.linear();
    const auto yaw = std::atan2(rotation(1, 0), rotation(0, 0));
    return Eigen::Translation<Scalar, 3>{transform.translation()}
         * Eigen::AngleAxis<Scalar>{yaw, Eigen::Matrix<Scalar, 3, 1>::UnitZ()};
}

} // namespace rmcs::lie
