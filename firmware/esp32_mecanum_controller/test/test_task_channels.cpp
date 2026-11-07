#include <gtest/gtest.h>

#include <atomic>
#include <deque>
#include <mutex>
#include <thread>

#include "telemetry/telemetry_mailbox.h"
#include "teleop/gesture_command_queue.h"

namespace {
class QueueBackend {
public:
    bool ready() const { return available; }
    bool send(const GestureEvent& event) {
        if (!ready() || events.size() == IGestureEventSource::kCapacity) return false;
        events.push_back(event);
        return true;
    }
    bool receive(GestureEvent& event) {
        if (events.empty()) return false;
        event = events.front();
        events.pop_front();
        return true;
    }
    bool available = true;
    std::deque<GestureEvent> events;
};

TEST(GestureCommandQueueTest, OverflowStopsEvenWhenFifoIsFull) {
    QueueBackend backend;
    GestureCommandQueue<QueueBackend> queue(backend);
    IGestureCommandSink& http = queue;
    IGestureEventSource& control = queue;
    for (unsigned i = 0; i < control.kCapacity; ++i) {
        ASSERT_TRUE(http.enqueue({100000 + i, GestureEvent::kCommand, 1}));
    }
    EXPECT_FALSE(http.enqueue({100100, GestureEvent::kArm, 0}));
    EXPECT_EQ(control.take_stop_requests(), control.kStopRequested | control.kPs4Requested);
    EXPECT_EQ(control.take_stop_requests(), 0u);
    EXPECT_TRUE(http.enqueue({100200, GestureEvent::kStop, 0}));
    EXPECT_EQ(control.take_stop_requests(), control.kStopRequested);
    EXPECT_EQ(backend.events.size(), control.kCapacity);
}

TEST(GestureCommandQueueTest, StopAndPs4RequestsMergeWithoutReplacingEachOther) {
    QueueBackend backend;
    GestureCommandQueue<QueueBackend> queue(backend);
    ASSERT_TRUE(queue.enqueue({10, GestureEvent::kStop, 0}));
    ASSERT_TRUE(queue.enqueue({11, GestureEvent::kPs4Mode, 0}));
    EXPECT_EQ(queue.take_stop_requests(), queue.kStopRequested | queue.kPs4Requested);
    EXPECT_TRUE(backend.events.empty());
}

TEST(GestureCommandQueueTest, PreservesFifoEventAgeAndFailsClosedWithoutBackend) {
    QueueBackend backend;
    GestureCommandQueue<QueueBackend> queue(backend);
    ASSERT_TRUE(queue.enqueue({123, GestureEvent::kCameraMode, 0}));
    ASSERT_TRUE(queue.enqueue({456, GestureEvent::kCommand, 2}));
    GestureEvent event;
    ASSERT_TRUE(queue.receive(event));
    EXPECT_EQ(event.received_at_us, 123u);
    ASSERT_TRUE(queue.receive(event));
    EXPECT_EQ(event.received_at_us, 456u);
    EXPECT_EQ(event.finger_count, 2);
    backend.available = false;
    EXPECT_FALSE(queue.ready());
    EXPECT_FALSE(queue.enqueue({789, GestureEvent::kArm, 0}));
    EXPECT_EQ(queue.take_stop_requests(), queue.kStopRequested | queue.kPs4Requested);
}

TEST(TelemetryMailboxTest, EmptyMailboxRemainsStaleEvenAtBootTime) {
    TelemetryMailbox<std::mutex> mailbox;
    const auto snapshot = mailbox.read_snapshot(0);
    EXPECT_TRUE(snapshot.stale);
    EXPECT_FALSE(snapshot.heartbeat_alive);
    EXPECT_FALSE(snapshot.drive_calibration_ready);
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
