#include <gtest/gtest.h>

#include <atomic>
#include <cstring>
#include <string>
#include <thread>

#include "console/bounded_line_output.h"
#include "diagnostic/json_writer.h"
#include "diagnostic/resource_json.h"

TEST(ResourceObservability, ServiceGapMeasuresOnlyIntervalsAndSurvivesWrap) {
    resource_metrics::ServiceGapMaximum gaps;
    EXPECT_FALSE(gaps.snapshot().available);
    gaps.observe(0xfffffff0u);
    EXPECT_FALSE(gaps.snapshot().available);
    gaps.observe(4);
    ASSERT_TRUE(gaps.snapshot().available);
    EXPECT_EQ(gaps.snapshot().maximum_us, 20u);
    gaps.observe(5004);
    EXPECT_EQ(gaps.snapshot().maximum_us, 5000u);
    gaps.observe(4005004);
    EXPECT_EQ(gaps.snapshot().maximum_us, 4000000u);
    gaps.observe(4010004);
    EXPECT_EQ(gaps.snapshot().maximum_us, 4000000u);
}

TEST(ResourceObservability, GapMaximumCanBeReadWhileItsTaskPublishes) {
    resource_metrics::ServiceGapMaximum gaps;
    std::atomic<bool> done{false};
    std::thread producer([&] {
        for (uint32_t sample = 0; sample <= 100000; ++sample)
            gaps.observe(sample * 5000u);
        done.store(true, std::memory_order_release);
    });
    uint32_t previous_maximum = 0;
    bool decreased = false;
    while (!done.load(std::memory_order_acquire)) {
        const auto sample = gaps.snapshot();
        decreased = decreased || sample.maximum_us < previous_maximum;
        previous_maximum = sample.maximum_us;
    }
    producer.join();
    EXPECT_FALSE(decreased);
    EXPECT_TRUE(gaps.snapshot().available);
    EXPECT_EQ(gaps.snapshot().maximum_us, 5000u);
}

TEST(ResourceObservability, ResourceJsonDistinguishesMissingFromMeasuredZero) {
    ResourceTelemetry resources;
    char encoded[2048]{};
    diagnostic::BoundedJsonWriter empty(encoded, sizeof(encoded));
    resource_metrics::append_resource_json(empty, resources);
    ASSERT_GT(empty.size(), 0u);
    EXPECT_NE(std::strstr(encoded, "\"core0_pct\":null"), nullptr);
    EXPECT_NE(std::strstr(encoded, "\"internal\":null"), nullptr);
    EXPECT_NE(std::strstr(encoded, "\"orc_control\":null"), nullptr);
    EXPECT_NE(std::strstr(encoded, "\"usb\":null"), nullptr);

    resources.cpu[0] = {true, 0};
    resources.task_stacks[0] = {true, 0};
    resources.usb_service_gap = {true, 0};
    diagnostic::BoundedJsonWriter measured(encoded, sizeof(encoded));
    resource_metrics::append_resource_json(measured, resources);
    ASSERT_GT(measured.size(), 0u);
    EXPECT_NE(std::strstr(encoded, "\"core0_pct\":0,"), nullptr);
    EXPECT_NE(std::strstr(encoded, "\"orc_control\":0,"), nullptr);
    EXPECT_NE(std::strstr(encoded, "\"usb\":0,"), nullptr);
}

TEST(ResourceObservability, WorstCaseResourceJsonFitsAndOverflowDiscardsWholeRecord) {
    ResourceTelemetry resources;
    resources.cpu_window_ms = UINT32_MAX;
    resources.cpu[0] = resources.cpu[1] = {true, 100};
    MemoryPoolUsage pool;
    pool.available = true;
    pool.static_bytes = pool.heap_total_bytes = pool.heap_free_bytes = UINT32_MAX;
    pool.min_free_bytes = pool.largest_free_block_bytes = UINT32_MAX;
    pool.used_bytes = pool.capacity_bytes = UINT32_MAX;
    pool.used_percent = 100;
    resources.internal_memory = resources.psram_memory = pool;
    for (auto& stack : resources.task_stacks) stack = {true, UINT32_MAX};
    resources.usb_service_gap = resources.wifi_service_gap = {true, UINT32_MAX};
    resources.output_queue_full_drops = resources.output_oversized_line_drops = UINT32_MAX;
    char encoded[2048]{};
    diagnostic::BoundedJsonWriter full(encoded, sizeof(encoded));
    resource_metrics::append_resource_json(full, resources);
    ASSERT_GT(full.size(), 0u);
    EXPECT_LT(full.size(), sizeof(encoded));
    EXPECT_EQ(full.size(), std::strlen(encoded));
    EXPECT_EQ(std::string(encoded).substr(full.size() - 2), "}}");

    char tiny[8]{};
    diagnostic::BoundedJsonWriter overflow(tiny, sizeof(tiny));
    resource_metrics::append_resource_json(overflow, resources);
    EXPECT_EQ(overflow.size(), 0u);
    diagnostic::BoundedJsonWriter absent(nullptr, 0);
    absent.append("ignored");
    EXPECT_EQ(absent.size(), 0u);
}

TEST(ResourceObservability, DropAggregationSaturatesInsteadOfWrapping) {
    EXPECT_EQ(resource_metrics::saturating_drop_sum(1, 2, 3, 4), 10u);
    EXPECT_EQ(resource_metrics::saturating_drop_sum(UINT32_MAX, 1, 0, 0), UINT32_MAX);
    EXPECT_EQ(resource_metrics::saturating_drop_sum(UINT32_MAX, UINT32_MAX,
                                                   UINT32_MAX, UINT32_MAX), UINT32_MAX);
}

namespace {
class RejectingLogQueue final : public queued_output::ILineQueue {
public:
    bool try_push(const queued_output::CompleteLine&) override { return false; }
    bool peek(queued_output::CompleteLine&) override { return false; }
    bool pop() override { return false; }
};
}

TEST(ResourceObservability, LogDropsCanBeSampledAcrossTasks) {
    RejectingLogQueue queue;
    queued_output::LinePublisher output(queue);
    std::atomic<bool> done{false};
    std::thread producer([&] {
        for (unsigned line = 0; line < 10000; ++line) output.write('\n');
        done.store(true, std::memory_order_release);
    });
    uint32_t previous_count = 0;
    bool decreased = false;
    while (!done.load(std::memory_order_acquire)) {
        const uint32_t count = output.queue_full_drops();
        decreased = decreased || count < previous_count;
        previous_count = count;
    }
    producer.join();
    EXPECT_FALSE(decreased);
    EXPECT_EQ(output.queue_full_drops(), 10000u);
    EXPECT_EQ(output.oversized_line_drops(), 0u);
}
