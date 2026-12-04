#include "localization/state_machine.hh"

#include <gtest/gtest.h>

namespace {

using namespace rmcs;

TEST(HealthStateMachineTest, InitialStateIsWaitingAndNotTrusted) {
    HealthStateMachine sm;
    EXPECT_EQ(sm.status(), HealthStatus::WAITING);
    EXPECT_EQ(sm.generation(), 0u);
    EXPECT_FALSE(sm.pose_trusted());
    EXPECT_FALSE(sm.tf_frozen());
}

TEST(HealthStateMachineTest, DegradesThenBecomesSuspectAndRecovers) {
    HealthStateMachine sm;
    sm.on_relocalization_succeeded("init");
    EXPECT_EQ(sm.status(), HealthStatus::NORMAL);
    EXPECT_EQ(sm.generation(), 1u);
    EXPECT_TRUE(sm.pose_trusted());
    EXPECT_FALSE(sm.tf_frozen());

    // 第一次冲突进入 OBS_DEGRADED，仍可信且不推进代次
    EXPECT_FALSE(sm.on_tracking_conflict("conflict 1", 3));
    EXPECT_EQ(sm.status(), HealthStatus::OBS_DEGRADED);
    EXPECT_TRUE(sm.pose_trusted());
    EXPECT_FALSE(sm.tf_frozen());
    EXPECT_EQ(sm.generation(), 1u);

    // 正常跟踪恢复 NORMAL
    sm.on_tracking_accepted();
    EXPECT_EQ(sm.status(), HealthStatus::NORMAL);
    EXPECT_EQ(sm.consecutive_conflicts(), 0);

    // 连续 3 次冲突跃迁到 SUSPECT，冻结 TF 并推进代次
    EXPECT_FALSE(sm.on_tracking_conflict("c1", 3));
    EXPECT_FALSE(sm.on_tracking_conflict("c2", 3));
    EXPECT_TRUE(sm.on_tracking_conflict("c3", 3));
    EXPECT_EQ(sm.status(), HealthStatus::SUSPECT);
    EXPECT_FALSE(sm.pose_trusted());
    EXPECT_TRUE(sm.tf_frozen());
    EXPECT_EQ(sm.generation(), 2u);
}

TEST(HealthStateMachineTest, FaultTransitionsToLostAndAdvancesGeneration) {
    HealthStateMachine sm;
    sm.on_relocalization_succeeded("init");
    const auto gen_before = sm.generation();

    sm.on_fault("odometry diverged");
    EXPECT_EQ(sm.status(), HealthStatus::LOST);
    EXPECT_FALSE(sm.pose_trusted());
    EXPECT_TRUE(sm.tf_frozen());
    EXPECT_GT(sm.generation(), gen_before);
}

} // namespace
