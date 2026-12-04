#include "common/lie.hh"

#include <gtest/gtest.h>

#include <numbers>

namespace {

using namespace rmcs;

TEST(LieTest, ExpLogRoundTrip) {
    const auto tangent = (lie::Vector6{} << 0.15, -0.25, 0.4, 1.2, -0.8, 0.35).finished();
    const auto transform = lie::exp(tangent);
    const auto recovered = lie::log(transform);
    EXPECT_TRUE(recovered.isApprox(tangent, 1e-6));
}

TEST(LieTest, ExpLogSmallAngle) {
    const auto tangent = (lie::Vector6{} << 1e-8, -2e-8, 3e-8, 0.5, -0.2, 0.1).finished();
    const auto recovered = lie::log(lie::exp(tangent));
    EXPECT_TRUE(recovered.isApprox(tangent, 1e-9));
}

TEST(LieTest, AdjointIdentity) {
    const auto T = lie::exp((lie::Vector6{} << 0.2, -0.1, 0.5, 2.0, -1.5, 0.7).finished());
    const auto d = (lie::Vector6{} << 0.01, -0.02, 0.03, 0.05, -0.04, 0.02).finished();

    const auto lhs = T * lie::exp(d);
    const auto rhs = lie::exp(lie::adjoint(T) * d) * T;
    EXPECT_TRUE(lhs.matrix().isApprox(rhs.matrix(), 1e-6));
}

TEST(LieTest, RightJacobianInverseFirstOrder) {
    const auto e = (lie::Vector6{} << 0.08, -0.05, 0.12, 0.3, -0.2, 0.1).finished();
    const auto d = (lie::Vector6{} << 1e-4, -2e-4, 1.5e-4, 3e-4, -1e-4, 2e-4).finished();

    const auto exact = lie::log(lie::exp(e) * lie::exp(d));
    const lie::Vector6 approx = e + lie::right_jacobian_inverse(e) * d;
    const lie::Vector6 naive = e + d;
    EXPECT_LT((exact - approx).norm(), 1e-5);
    EXPECT_LT((exact - approx).norm(), 0.1 * (exact - naive).norm());
}

TEST(LieTest, LevelPreservesTranslationAndYaw) {
    const auto yaw = 0.6f;
    const auto pitch = 0.2f;
    const auto roll = -0.15f;
    const Eigen::Isometry3f T =
        Eigen::Translation3f{1.5f, -2.5f, 0.4f}
        * Eigen::AngleAxisf{yaw, Eigen::Vector3f::UnitZ()}
        * Eigen::AngleAxisf{pitch, Eigen::Vector3f::UnitY()}
        * Eigen::AngleAxisf{roll, Eigen::Vector3f::UnitX()};

    const auto leveled = lie::level(T);
    EXPECT_TRUE(leveled.translation().isApprox(T.translation(), 1e-6f));
    EXPECT_NEAR(leveled.linear()(2, 2), 1.0f, 1e-6f);
    const auto leveled_yaw = std::atan2(leveled.linear()(1, 0), leveled.linear()(0, 0));
    EXPECT_NEAR(leveled_yaw, yaw, 1e-5f);
}

} // namespace
