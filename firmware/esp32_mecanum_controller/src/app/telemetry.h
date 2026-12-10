#pragma once

#include "control_loop/control_loop.h"
#include "odometry/odometry.h"
#include "control_loop/runtime_state.h"
#include "diagnostic/resource_metrics.h"
#include "teleop/ps4_mapper.h"
#include "teleop/remote_lease.h"

struct Ps4DriveDiagnostics {
    bool scan_fresh = false;
    bool outputs_safe = false;
    bool forced_stop = false;
    bool waiting_neutral_after_stop = false;
    bool waiting_neutral_after_disconnect = false;
    bool eligible_at_selection = false;
    bool proximity_blocked = false;
};

struct TelemetrySnapshot {
    uint32_t captured_at_us = 0;
    uint32_t control_cycle_us = 0;
    uint32_t control_max_cycle_us = 0;
    uint32_t control_deadline_misses = 0;
    bool stale = true;
    // Current-cycle interlock, separate from the cumulative diagnostic count.
    bool control_deadline_ok = false;
    RuntimeState state = RuntimeState::kCalibrationLocked;
    RuntimeFault fault = RuntimeFault::kCalibration;
    StopReason stop_reason = StopReason::kNeverCommanded;

    bool drive_calibration_ready = false;
    bool odometry_calibration_ready = false;
    bool motor_driver_ready = false;
    bool motor_driver_io_ok = false;
    bool ps4_receiver_ready = false;
    bool ps4_connected = false;
    uint8_t ps4_packet_bytes = 0;
    uint8_t ps4_status_byte = 0;
    bool imu_ready = false;
    bool heartbeat_alive = false;
    bool control_watchdog_ready = false;

    float battery_v = 0.0f;
    bool wifi_telemetry_connected = false;
    char wifi_telemetry_ip[16] = {};
    Ps4MapResult teleop{};
    RemoteStatus remote{};
    bool ps4_active = false;
    Ps4DriveDiagnostics ps4_drive{};
    float motor_duty[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    int conveyor_percent = 0;
    OdometryTelemetry odometry{};
    ResourceTelemetry resources{};
};

class ITelemetrySource {
public:
    virtual ~ITelemetrySource() = default;
    virtual TelemetrySnapshot read_snapshot(uint32_t now_us) const = 0;
};

class ITelemetryMailbox : public ITelemetrySource {
public:
    virtual void publish_wifi_status(bool connected, const char* ip_address) = 0;
};

// Consumers must not advertise a live control task from an old snapshot.
// Keep commanded duties as history: stale telemetry cannot prove a stop.
inline TelemetrySnapshot telemetry_snapshot_for_read(TelemetrySnapshot snapshot,
                                                      uint32_t now_us) {
    snapshot.stale = now_us - snapshot.captured_at_us >= 250000u;
    if (snapshot.stale) {
        snapshot.heartbeat_alive = false;
        snapshot.control_deadline_ok = false;
        if (snapshot.state != RuntimeState::kDiagnostic &&
            snapshot.state != RuntimeState::kCalibrationLocked) {
            snapshot.state = RuntimeState::kFaultDisconnected;
            snapshot.fault = RuntimeFault::kHeartbeatExpired;
        }
    }
    return snapshot;
}

#ifdef ARDUINO

#include <Arduino.h>

class TelemetryReporter {
public:
    explicit TelemetryReporter(Print& out) : out_(out) {}

    void print(const TelemetrySnapshot& snapshot) const;

private:
    Print& out_;
};

#endif  // ARDUINO
