#include <gtest/gtest.h>

#include "diagnostic/resource_metrics.h"

TEST(ResourceMetricsTest, CalculatesPerCoreBusyPercentage) {
    uint8_t busy_percent = 0;

    ASSERT_TRUE(resource_metrics::calculate_cpu_busy_percent(250000, 1000000,
                                                              busy_percent));
    EXPECT_EQ(busy_percent, 75);
}

TEST(ResourceMetricsTest, ContinuousIdleSamplesDoNotCountBusyGaps) {
    uint64_t previous_us = 1000;
    uint64_t idle_us = 0;

    // Each millisecond contains 900 us of task execution followed by 100 us
    // of idle time. Counting only whether idle ran in the tick would report 0%.
    for (int tick = 0; tick < 1000; ++tick) {
        const uint64_t after_busy_us = previous_us + 900;
        idle_us += resource_metrics::continuous_idle_span_us(
            previous_us, after_busy_us, 25);
        previous_us = after_busy_us;
        for (int sample = 0; sample < 10; ++sample) {
            const uint64_t next_us = previous_us + 10;
            idle_us += resource_metrics::continuous_idle_span_us(
                previous_us, next_us, 25);
            previous_us = next_us;
        }
    }

    uint8_t busy_percent = 0;
    ASSERT_TRUE(resource_metrics::calculate_cpu_busy_percent(
        idle_us, 1000000, busy_percent));
    EXPECT_EQ(busy_percent, 90);
}

TEST(ResourceMetricsTest, RoundsCpuPercentageAndClampsSamplingRace) {
    uint8_t busy_percent = 0;

    ASSERT_TRUE(resource_metrics::calculate_cpu_busy_percent(2, 3,
                                                              busy_percent));
    EXPECT_EQ(busy_percent, 33);

    ASSERT_TRUE(resource_metrics::calculate_cpu_busy_percent(101, 100,
                                                              busy_percent));
    EXPECT_EQ(busy_percent, 0);
}

TEST(ResourceMetricsTest, RejectsCpuWindowWithoutElapsedTime) {
    uint8_t busy_percent = 42;
    EXPECT_FALSE(resource_metrics::calculate_cpu_busy_percent(0, 0,
                                                               busy_percent));
    EXPECT_EQ(busy_percent, 42);
}

TEST(ResourceMetricsTest, CombinesStaticAndHeapMemory) {
    MemoryPoolUsage usage;

    ASSERT_TRUE(resource_metrics::calculate_memory_pool(
        100, 900, 600, 550, 400, usage));
    EXPECT_TRUE(usage.available);
    EXPECT_EQ(usage.used_bytes, 400);
    EXPECT_EQ(usage.capacity_bytes, 1000);
    EXPECT_EQ(usage.used_percent, 40);
    EXPECT_EQ(usage.static_bytes, 100);
    EXPECT_EQ(usage.heap_free_bytes, 600);
    EXPECT_EQ(usage.min_free_bytes, 550);
    EXPECT_EQ(usage.largest_free_block_bytes, 400);
}

TEST(ResourceMetricsTest, ReportsFullyUsedPoolAsOneHundredPercent) {
    MemoryPoolUsage usage;

    ASSERT_TRUE(resource_metrics::calculate_memory_pool(
        128, 512, 0, 0, 0, usage));
    EXPECT_EQ(usage.used_bytes, 640);
    EXPECT_EQ(usage.capacity_bytes, 640);
    EXPECT_EQ(usage.used_percent, 100);
}

TEST(ResourceMetricsTest, MarksMissingOrInconsistentPoolUnavailable) {
    MemoryPoolUsage usage;

    EXPECT_FALSE(resource_metrics::calculate_memory_pool(
        0, 0, 0, 0, 0, usage));
    EXPECT_FALSE(usage.available);

    EXPECT_FALSE(resource_metrics::calculate_memory_pool(
        0, 100, 101, 0, 0, usage));
    EXPECT_FALSE(usage.available);

    EXPECT_FALSE(resource_metrics::calculate_memory_pool(
        0, 100, 10, 0, 11, usage));
    EXPECT_FALSE(usage.available);
}
