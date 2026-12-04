#include "fusion/uwb_fusion.hh"
#include "localization/drift_filter.hh"

#include <gtest/gtest.h>

#include <numbers>

namespace {

using namespace rmcs;

TEST(UwbFusionTest, FiltersOutOfOrderAndRepeatedSamples) {
    UwbFusion::Config cfg;
    cfg.enabled = true;
    cfg.use_z = false;
    cfg.min_position_delta = 1e-3;
    cfg.max_repeat_interval = 0.5;
    UwbFusion uwb{cfg};

    EXPECT_TRUE(uwb.ingest(1.0, Eigen::Vector3d{1.0, 2.0, 0.0}));
    // 乱序拒绝
    EXPECT_FALSE(uwb.ingest(0.9, Eigen::Vector3d{1.5, 2.0, 0.0}));
    // 短间隔重复保持样本拒绝
    EXPECT_FALSE(uwb.ingest(1.1, Eigen::Vector3d{1.0, 2.0, 0.0}));
    // 位置变化接受
    EXPECT_TRUE(uwb.ingest(1.2, Eigen::Vector3d{1.05, 2.0, 0.0}));
    // 超过 max_repeat_interval 后相同位置也可接受
    EXPECT_TRUE(uwb.ingest(1.8, Eigen::Vector3d{1.05, 2.0, 0.0}));
}

TEST(UwbFusionTest, IntegratesWithDriftFilterAndPreservesZWhen2D) {
    UwbFusion::Config uwb_cfg;
    uwb_cfg.enabled = true;
    uwb_cfg.use_z = false;
    uwb_cfg.position_sigma_xy = 0.05;
    uwb_cfg.antenna_in_base = Eigen::Vector3d{0.1, 0.0, 0.2};
    UwbFusion uwb{uwb_cfg};

    ASSERT_TRUE(uwb.ingest(1.0, Eigen::Vector3d{0.16, -0.04, 5.0}));

    const Eigen::Isometry3f est_wo = Eigen::Isometry3f::Identity();
    const Eigen::Isometry3f odom_base = Eigen::Isometry3f::Identity();
    const auto obs = uwb.build_observation(est_wo, odom_base);
    ASSERT_TRUE(obs.has_value());

    constexpr auto rad = std::numbers::pi / 180.0;
    DriftFilter filter;
    filter.initialize({
        .initial_rotation_sigma = 1.0 * rad,
        .initial_translation_sigma = 0.2,
        .translation_drift_per_meter = 0.02,
        .rotation_drift_per_meter = 0.1 * rad,
        .rotation_drift_per_radian = 0.2 * rad,
        .max_observation_sigma = 0.2,
        .max_rotation_sigma = 0.2,
        .chi2_thresholds = {13.3, 18.4, 22.7, 26.6, 30.2, 33.6},
    });
    filter.reset(est_wo, odom_base);

    const auto updated = filter.update(obs->world_from_odom, obs->information);
    ASSERT_TRUE(updated.has_value());
    // 天线预测在 (0.1, 0.0)，观测在 (0.16, -0.04)，期望向 (+0.06, -0.04) 拉近且 z 保持 0
    EXPECT_GT(updated->translation().x(), 0.02f);
    EXPECT_LT(updated->translation().y(), -0.01f);
    EXPECT_NEAR(updated->translation().z(), 0.0f, 1e-4f);
}

} // namespace
