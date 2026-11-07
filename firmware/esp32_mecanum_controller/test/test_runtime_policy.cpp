#include <gtest/gtest.h>

#include "control_loop/runtime_policy.h"

TEST(RuntimePolicyTest, ReconnectBackoffIsWrapSafeAndBounded) {
    ReconnectBackoff backoff(100);
    EXPECT_TRUE(backoff.due(0));
    backoff.schedule(0xFFFFFFF0u);
    EXPECT_FALSE(backoff.due(50));
    EXPECT_TRUE(backoff.due(100));
}
TEST(RuntimePolicyTest, HeartbeatExpiresAfterConfiguredStall) {
    RuntimeHeartbeat heartbeat(100);
    EXPECT_FALSE(heartbeat.alive(0));
    heartbeat.feed(1000);
    EXPECT_TRUE(heartbeat.alive(1099));
    EXPECT_FALSE(heartbeat.alive(1100));
}

TEST(RuntimePolicyTest, TaskStartRetryWaitsOneSecondAndRestoresAvailability) {
    TaskStartRetry retry(1000);
    EXPECT_TRUE(retry.due(500));

    retry.failed(500);
    EXPECT_FALSE(retry.due(1499));
    EXPECT_TRUE(retry.due(1500));

    retry.succeeded();
    EXPECT_TRUE(retry.started());
    EXPECT_FALSE(retry.due(1501));
}

TEST(RuntimePolicyTest, TaskStartRetryDeadlineSurvivesMillisecondWrap) {
    TaskStartRetry retry(1000);
    retry.failed(0xFFFFFF00u);

    EXPECT_FALSE(retry.due(0x000002E7u));
    EXPECT_TRUE(retry.due(0x000002E8u));
}

TEST(RuntimePolicyTest, TaskDelaySkipsMissedPeriodsWithoutCatchup) {
    uint32_t previous_wake = 100;
    EXPECT_EQ(skip_missed_task_periods(previous_wake, 119u, 20u), 0u);
    EXPECT_EQ(previous_wake, 100u);
    EXPECT_EQ(skip_missed_task_periods(previous_wake, 120u, 20u), 1u);
    EXPECT_EQ(previous_wake, 120u);
    EXPECT_EQ(skip_missed_task_periods(previous_wake, 181u, 20u), 3u);
    EXPECT_EQ(previous_wake, 180u);
    EXPECT_GT(previous_wake + 20u, 181u);
}

TEST(RuntimePolicyTest, TaskDelayRebaseSurvivesTickWrap) {
    uint32_t previous_wake = 0xFFFFFFF0u;
    EXPECT_EQ(skip_missed_task_periods(previous_wake, 3u, 20u), 0u);
    EXPECT_EQ(skip_missed_task_periods(previous_wake, 4u, 20u), 1u);
    EXPECT_EQ(previous_wake, 4u);
    EXPECT_EQ(skip_missed_task_periods(previous_wake, 65u, 20u), 3u);
    EXPECT_EQ(previous_wake, 64u);
}
