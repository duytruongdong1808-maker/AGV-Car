#pragma once

#include <cstdint>

#include "teleop/gesture_lease.h"

struct GestureEvent {
    enum Kind : uint8_t { kArm = 1, kCommand, kStop, kPs4Mode, kCameraMode };
    uint32_t received_at_us = 0;
    uint8_t kind = 0;
    uint8_t finger_count = 0;
};

class IGestureCommandSink {
public:
    virtual ~IGestureCommandSink() = default;
    virtual bool ready() const = 0;
    virtual bool enqueue(const GestureEvent& event) = 0;
};

class IGestureEventSource {
public:
    static constexpr uint32_t kStopRequested = 1;
    static constexpr uint32_t kPs4Requested = 2;
    static constexpr unsigned kCapacity = 8;
    virtual ~IGestureEventSource() = default;
    virtual bool receive(GestureEvent& event) = 0;
    virtual uint32_t take_stop_requests() = 0;
};

struct GestureInterlocks {
    bool calibration_ready = false;
    bool motor_ready = false;
    bool heartbeat_alive = false;
    bool watchdog_ready = false;
    bool ps4_live = false;
    bool diagnostic = false;

    bool clear() const {
        return calibration_ready && motor_ready && heartbeat_alive &&
               watchdog_ready && !ps4_live && !diagnostic;
    }
};

// Runs only in the control task, with current hardware health. Stop flags
// bypass the FIFO; every drain is bounded even if a producer keeps sending.
class GestureEventProcessor {
public:
    static bool stop_if_requested(IGestureEventSource& source,
                                  GestureLease& lease) {
        const uint32_t flags = source.take_stop_requests();
        if (flags == 0) return false;
        if (flags & IGestureEventSource::kPs4Requested) {
            lease.select_mode(GestureLease::ControlMode::kPs4, false);
        } else {
            lease.stop();
        }
        GestureEvent discarded;
        for (unsigned i = 0; i < IGestureEventSource::kCapacity; ++i) {
            if (!source.receive(discarded)) break;
        }
        return true;
    }

    static void process(IGestureEventSource& source, GestureLease& lease,
                        const GestureInterlocks& interlocks, uint32_t now_us,
                        uint32_t (*clock_us)() = nullptr) {
        if (stop_if_requested(source, lease)) return;
        GestureEvent event;
        for (unsigned i = 0; i < IGestureEventSource::kCapacity; ++i) {
            if (stop_if_requested(source, lease) || !source.receive(event)) return;
            if (event.kind == GestureEvent::kStop) {
                lease.stop();
                continue;
            }
            if (event.kind == GestureEvent::kPs4Mode) {
                lease.select_mode(GestureLease::ControlMode::kPs4, false);
                continue;
            }
            // Producers may enqueue during this drain, after its start stamp.
            const uint32_t event_now_us = clock_us != nullptr ? clock_us() : now_us;
            if (event_now_us - event.received_at_us >= GestureLease::kTimeoutUs ||
                !interlocks.clear()) {
                lease.stop();
                continue;
            }
            if (event.kind == GestureEvent::kCameraMode) {
                lease.select_mode(GestureLease::ControlMode::kCamera, false);
            } else if (event.kind == GestureEvent::kArm) {
                lease.arm(event.received_at_us, true, true, true, false);
            } else if (event.kind == GestureEvent::kCommand) {
                // A command received after a lease gap cannot silently rearm.
                // A queued command received before expiry can still refresh.
                lease.update(event.received_at_us, false);
                lease.set_finger_count(event.finger_count,
                                       event.received_at_us, false);
            }
        }
        stop_if_requested(source, lease);
    }
};
