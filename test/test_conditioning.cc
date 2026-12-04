#include "registration/pose_conditioning.hh"
#include "registration/registration_quality.hh"

#include <gtest/gtest.h>

namespace {

using namespace rmcs;

TEST(PoseConditioningTest, FullRankBalancedHessian) {
    // 旋转块量级 10000，平移块量级 100（模拟真实 rad vs m 尺度差异）
    lie::Matrix6 H = lie::Matrix6::Zero();
    H.topLeftCorner<3, 3>() = Eigen::Matrix3d::Identity() * 10000.0;
    H.bottomRightCorner<3, 3>() = Eigen::Matrix3d::Identity() * 100.0;

    const auto analysis = analyze_pose_hessian(H, 100.0);
    EXPECT_TRUE(analysis.valid);
    EXPECT_EQ(analysis.observable_rank, 6);
    EXPECT_NEAR(analysis.rotation_condition, 1.0, 1e-6);
    EXPECT_NEAR(analysis.translation_condition, 1.0, 1e-6);
    for (const bool weak : analysis.weak_directions) {
        EXPECT_FALSE(weak);
    }
}

TEST(PoseConditioningTest, DetectsCorridorTranslationDegeneracy) {
    // 沿 X 轴无约束（走廊退化：tx 对应 index 3）
    lie::Matrix6 H = lie::Matrix6::Zero();
    H.diagonal() << 500.0, 500.0, 500.0, 0.0, 200.0, 200.0;

    const auto analysis = analyze_pose_hessian(H, 100.0);
    EXPECT_TRUE(analysis.valid);
    EXPECT_EQ(analysis.observable_rank, 5);
    EXPECT_TRUE(analysis.weak_directions[3]);
    EXPECT_FALSE(analysis.weak_directions[4]);
    EXPECT_FALSE(analysis.weak_directions[5]);
}

TEST(RegistrationQualityTest, RejectsDegenerateAnchorButAcceptsGeometry) {
    Registration::Result res{
        .transformation = Eigen::Isometry3f::Identity(),
        .fitness = 0.01,
        .points = 1000,
        .inliers = 900,
        .error = 4.5,
        .hessian = lie::Matrix6::Zero(),
    };
    res.hessian.diagonal() << 500.0, 500.0, 500.0, 0.0, 200.0, 200.0;

    const auto q = evaluate_registration_quality(res, {});
    EXPECT_TRUE(q.geometry_verified);
    EXPECT_FALSE(q.anchor_valid);
    EXPECT_EQ(q.hessian.observable_rank, 5);
}

TEST(RegistrationQualityTest, AcceptsFullRankAnchor) {
    Registration::Result res{
        .transformation = Eigen::Isometry3f::Identity(),
        .fitness = 0.01,
        .points = 1000,
        .inliers = 900,
        .error = 4.5,
        .hessian = lie::Matrix6::Identity() * 500.0,
    };

    const auto q = evaluate_registration_quality(res, {});
    EXPECT_TRUE(q.geometry_verified);
    EXPECT_TRUE(q.anchor_valid);
    EXPECT_EQ(q.hessian.observable_rank, 6);
}

} // namespace
