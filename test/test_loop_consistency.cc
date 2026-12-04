#include "mapping/loop_consistency.hh"

#include <gtest/gtest.h>

#include <numbers>

namespace {

using namespace rmcs;

TEST(LoopConsistencyTest, RejectsLargeZAndTilt) {
    LoopConsistencyChecker checker;

    const Eigen::Isometry3d valid{Eigen::Translation3d{1.0, -0.5, 0.1}};
    EXPECT_TRUE(checker.validate_geometry(valid));

    const Eigen::Isometry3d bad_z{Eigen::Translation3d{0.0, 0.0, 1.2}};
    EXPECT_FALSE(checker.validate_geometry(bad_z));

    const Eigen::Isometry3d bad_tilt{
        Eigen::AngleAxisd{25.0 * std::numbers::pi / 180.0, Eigen::Vector3d::UnitX()}};
    EXPECT_FALSE(checker.validate_geometry(bad_tilt));
}

TEST(LoopConsistencyTest, PairwiseConsistencyAcceptsConsistentAndRejectsOutlier) {
    LoopConsistencyChecker::Config cfg;
    cfg.min_consistent_pairs = 1;
    LoopConsistencyChecker checker{cfg};

    const Eigen::Isometry3d from_a{Eigen::Translation3d{0.0, 0.0, 0.0}};
    const Eigen::Isometry3d to_a{Eigen::Translation3d{1.0, 0.0, 0.0}};
    const Eigen::Isometry3d from_b{Eigen::Translation3d{0.0, 1.0, 0.0}};
    const Eigen::Isometry3d to_b{Eigen::Translation3d{1.0, 1.0, 0.0}};

    const LoopConsistencyChecker::CandidateRecord rec_a{
        .from_index = 0,
        .to_index = 20,
        .from_pose = from_a,
        .to_pose = to_a,
        .measured_from_to = from_a.inverse() * to_a,
    };
    const LoopConsistencyChecker::CandidateRecord rec_b_good{
        .from_index = 1,
        .to_index = 21,
        .from_pose = from_b,
        .to_pose = to_b,
        .measured_from_to = from_b.inverse() * to_b,
    };
    const LoopConsistencyChecker::CandidateRecord rec_b_outlier{
        .from_index = 2,
        .to_index = 22,
        .from_pose = from_b,
        .to_pose = to_b,
        .measured_from_to = Eigen::Isometry3d{Eigen::Translation3d{5.0, 0.0, 0.0}},
    };

    // 首条无历史支持，记入历史但未达 min_consistent_pairs = 1
    EXPECT_FALSE(checker.accept(rec_a));
    // 第二条与首条闭环自洽 -> 通过
    EXPECT_TRUE(checker.accept(rec_b_good));
    // 第三条与历史冲突 -> 拒绝
    EXPECT_FALSE(checker.accept(rec_b_outlier));
}

} // namespace
