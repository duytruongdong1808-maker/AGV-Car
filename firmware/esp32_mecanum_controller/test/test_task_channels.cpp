#include <gtest/gtest.h>

#include <atomic>
#include <mutex>
#include <thread>

#include "telemetry/telemetry_mailbox.h"

namespace {
TEST(TelemetryMailboxTest, EmptyMailboxRemainsStaleEvenAtBootTime) {
    TelemetryMailbox<std::mutex> mailbox;
    const auto snapshot = mailbox.read_snapshot(0);
    EXPECT_TRUE(snapshot.stale);
    EXPECT_FALSE(snapshot.heartbeat_alive);
    EXPECT_FALSE(snapshot.drive_calibration_ready);
}

TEST(TelemetryMailboxTest, WifiStatusIsPublishedAndClearedAtomically) {
    TelemetryMailbox<std::mutex> mailbox;
    mailbox.publish_wifi_status(true, "192.168.1.42");
    auto snapshot = mailbox.read_snapshot(0);
    EXPECT_TRUE(snapshot.wifi_telemetry_connected);
    EXPECT_STREQ(snapshot.wifi_telemetry_ip, "192.168.1.42");

    TelemetrySnapshot control;
    control.captured_at_us = 1;
    control.heartbeat_alive = true;
    mailbox.publish_control(control);
    snapshot = mailbox.read_snapshot(2);
    EXPECT_TRUE(snapshot.wifi_telemetry_connected);
    EXPECT_STREQ(snapshot.wifi_telemetry_ip, "192.168.1.42");

    mailbox.publish_wifi_status(false, nullptr);
    snapshot = mailbox.read_snapshot(2);
    EXPECT_FALSE(snapshot.wifi_telemetry_connected);
    EXPECT_STREQ(snapshot.wifi_telemetry_ip, "");
}

TEST(TelemetryMailboxTest, IndependentProducersPreserveEachOthersFieldsAndAging) {
    TelemetryMailbox<std::mutex> mailbox;
    ResourceTelemetry resources;
    resources.cpu_window_ms = 1000;
    mailbox.publish_resources(resources);
    TelemetrySnapshot control;
    control.captured_at_us = 0xFFFF0000u;
    control.heartbeat_alive = true;
    control.state = RuntimeState::kDriving;
    control.motor_duty[0] = 0.5f;
    mailbox.publish_control(control);
    auto read = mailbox.read_snapshot(control.captured_at_us + 249999u);
    EXPECT_EQ(read.resources.cpu_window_ms, 1000u);
    EXPECT_FALSE(read.stale);
    resources.cpu_window_ms = 2000;
    mailbox.publish_resources(resources);
    read = mailbox.read_snapshot(control.captured_at_us + 250000u);
    EXPECT_EQ(read.resources.cpu_window_ms, 2000u);
    EXPECT_TRUE(read.stale);
    EXPECT_FALSE(read.heartbeat_alive);
    EXPECT_EQ(read.fault, RuntimeFault::kHeartbeatExpired);
    EXPECT_FLOAT_EQ(read.motor_duty[0], 0.5f);
    EXPECT_TRUE(control.heartbeat_alive);
}

TEST(TelemetryMailboxTest, ConcurrentCopiesDoNotTearControlOrResourceSnapshots) {
    TelemetryMailbox<std::mutex> mailbox;
    constexpr uint32_t kUpdates = 3000;
    std::atomic<unsigned> done{0};
    std::atomic<bool> start{false};
    std::thread control([&] {
        while (!start.load(std::memory_order_acquire)) std::this_thread::yield();
        for (uint32_t i = 1; i <= kUpdates; ++i) {
            TelemetrySnapshot snapshot;
            snapshot.captured_at_us = i;
            snapshot.control_cycle_us = i;
            snapshot.control_max_cycle_us = i;
            mailbox.publish_control(snapshot);
        }
        done.fetch_add(1, std::memory_order_release);
    });
    std::thread resources([&] {
        while (!start.load(std::memory_order_acquire)) std::this_thread::yield();
        for (uint32_t i = 1; i <= kUpdates; ++i) {
            ResourceTelemetry snapshot;
            snapshot.cpu_window_ms = i;
            snapshot.internal_memory.used_bytes = i;
            mailbox.publish_resources(snapshot);
        }
        done.fetch_add(1, std::memory_order_release);
    });
    start.store(true, std::memory_order_release);
    bool torn = false;
    do {
        const auto snapshot = mailbox.read_snapshot(kUpdates);
        torn |= snapshot.captured_at_us != snapshot.control_cycle_us ||
                snapshot.control_cycle_us != snapshot.control_max_cycle_us ||
                snapshot.resources.cpu_window_ms != snapshot.resources.internal_memory.used_bytes;
    } while (done.load(std::memory_order_acquire) != 2);
    control.join();
    resources.join();
    EXPECT_FALSE(torn);
    const auto final = mailbox.read_snapshot(kUpdates);
    EXPECT_EQ(final.control_cycle_us, kUpdates);
    EXPECT_EQ(final.resources.cpu_window_ms, kUpdates);
}
}  // namespace
