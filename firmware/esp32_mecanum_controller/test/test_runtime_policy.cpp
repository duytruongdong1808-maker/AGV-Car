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

TEST(RuntimePolicyTest, SchedulerRunsOnDeadlineAndSkipsMissedPeriods) {
    ControlTickScheduler scheduler(20000);
    scheduler.reset(100000);

    EXPECT_TRUE(scheduler.due_and_advance(100000));
    EXPECT_EQ(scheduler.next_tick_us(), 120000u);
    EXPECT_FALSE(scheduler.due_and_advance(119999));
    EXPECT_TRUE(scheduler.due_and_advance(120000));

    EXPECT_TRUE(scheduler.due_and_advance(181000));
    EXPECT_EQ(scheduler.next_tick_us(), 200000u);
    EXPECT_FALSE(scheduler.due_and_advance(181000));
}

TEST(RuntimePolicyTest, SchedulerDeadlineSurvivesMicrosecondWrap) {
    ControlTickScheduler scheduler(20);
    scheduler.reset(0xFFFFFFF0u);

    EXPECT_TRUE(scheduler.due_and_advance(0xFFFFFFF0u));
    EXPECT_EQ(scheduler.next_tick_us(), 4u);
    EXPECT_FALSE(scheduler.due_and_advance(0xFFFFFFFAu));
    EXPECT_TRUE(scheduler.due_and_advance(4u));
    EXPECT_EQ(scheduler.next_tick_us(), 24u);
}
