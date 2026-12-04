#include "localization/drift_filter.hh"

#include <gtest/gtest.h>

#include <numbers>

namespace {

using namespace rmcs;

auto make_default_config() -> DriftFilter::Config {
    constexpr auto rad = std::numbers::pi / 180.0;
    return {
        .initial_rotation_sigma = 1.0 * rad,
        .initial_translation_sigma = 0.1,
        .translation_drift_per_meter = 0.02,
        .rotation_drift_per_meter = 0.1 * rad,
        .rotation_drift_per_radian = 0.2 * rad,
        .max_observation_sigma = 0.1,
        .chi2_thresholds = {13.3, 18.4, 22.7, 26.6, 30.2, 33.6},
    };
}

TEST(DriftFilterTest, FullObservableUpdatePullsTowardMeasurement) {
    DriftFilter filter;
    filter.initialize(make_default_config());
    filter.reset(Eigen::Isometry3f::Identity(), Eigen::Isometry3f::Identity());

    filter.predict(Eigen::Isometry3f{Eigen::Translation3f{1.0f, 0.0f, 0.0f}});

    const Eigen::Isometry3f measured{Eigen::Translation3f{0.05f, -0.03f, 0.0f}};
    const DriftFilter::Matrix6 info = DriftFilter::Matrix6::Identity() * 1000.0;
    const auto updated = filter.update(measured, info);

    ASSERT_TRUE(updated.has_value());
    EXPECT_GT(updated->translation().x(), 0.02f);
    EXPECT_LT(updated->translation().y(), -0.01f);
}

TEST(DriftFilterTest, RejectsAllWeakInformation) {
    DriftFilter filter;
    filter.initialize(make_default_config());
    filter.reset(Eigen::Isometry3f::Identity(), Eigen::Isometry3f::Identity());

    const DriftFilter::Matrix6 weak_info = DriftFilter::Matrix6::Identity() * 10.0;
    const auto result = filter.update(Eigen::Isometry3f::Identity(), weak_info);

    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error().kind, Rejection::Kind::WEAK);
}

TEST(DriftFilterTest, RejectsLargeInnovationAsConflict) {
    DriftFilter filter;
    filter.initialize(make_default_config());
    filter.reset(Eigen::Isometry3f::Identity(), Eigen::Isometry3f::Identity());

    const Eigen::Isometry3f bad_measured{Eigen::Translation3f{2.0f, 0.0f, 0.0f}};
    const DriftFilter::Matrix6 info = DriftFilter::Matrix6::Identity() * 1000.0;
    const auto result = filter.update(bad_measured, info);

    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error().kind, Rejection::Kind::CONFLICT);
}

TEST(DriftFilterTest, PartialObservableOnlyUpdatesStrongDirections) {
    DriftFilter filter;
    filter.initialize(make_default_config());
    filter.reset(Eigen::Isometry3f::Identity(), Eigen::Isometry3f::Identity());

    // 仅 tx (index 3) 可观，其余方向退化
    DriftFilter::Matrix6 info = DriftFilter::Matrix6::Zero();
    info(3, 3) = 2000.0;

    const Eigen::Isometry3f measured{Eigen::Translation3f{0.04f, 0.5f, 0.0f}};
    const auto updated = filter.update(measured, info);

    ASSERT_TRUE(updated.has_value());
    EXPECT_GT(updated->translation().x(), 0.02f);
    EXPECT_NEAR(updated->translation().y(), 0.0f, 1e-4f);

    // Joseph 更新后协方差保持严格对称正定
    const auto& P = filter.current_covariance();
    EXPECT_TRUE(P.isApprox(P.transpose(), 1e-12));
    EXPECT_GT(Eigen::SelfAdjointEigenSolver<DriftFilter::Matrix6>{P}.eigenvalues().minCoeff(), 0.0);
}

TEST(DriftFilterTest, SeparateRotationAndTranslationScales) {
    auto cfg = make_default_config();
    cfg.max_observation_sigma = 0.1;  // 平移阈值 0.1 m -> 信息阈值 100
    cfg.max_rotation_sigma = 0.02;    // 旋转阈值 0.02 rad -> 信息阈值 2500

    DriftFilter filter;
    filter.initialize(cfg);
    filter.reset(Eigen::Isometry3f::Identity(), Eigen::Isometry3f::Identity());

    // 旋转信息 500（低于 2500 不可观），平移信息 500（高于 100 可观）
    DriftFilter::Matrix6 info = DriftFilter::Matrix6::Zero();
    info(2, 2) = 500.0;
    info(3, 3) = 500.0;

    const Eigen::Isometry3f measured =
        Eigen::Translation3f{0.05f, 0.0f, 0.0f}
        * Eigen::AngleAxisf{0.05f, Eigen::Vector3f::UnitZ()};
    const auto updated = filter.update(measured, info);

    ASSERT_TRUE(updated.has_value());
    EXPECT_GT(updated->translation().x(), 0.02f);
    const float yaw = std::atan2(updated->linear()(1, 0), updated->linear()(0, 0));
    EXPECT_NEAR(yaw, 0.0f, 1e-4f);
}

} // namespace
