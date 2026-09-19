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
