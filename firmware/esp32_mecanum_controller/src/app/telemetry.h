#pragma once

#include "control_loop/control_loop.h"
#include "control_loop/encoder_start_assist.h"
#include "odometry/odometry.h"
#include "control_loop/runtime_state.h"
#include "diagnostic/resource_metrics.h"
#include "teleop/ps4_mapper.h"
#include "teleop/remote_lease.h"

// Observed PS4 drive gate, not a command or a permission token.
enum class Ps4DriveGate : uint8_t {
    kUnknown, kRvizSelected, kAutoLocked, kHardwareInterlock, kReceiverUnavailable,
    kPacketNotFresh, kStopRequested, kAwaitingNeutral, kScanMissing, kScanInvalid,
    kScanStale, kProximityHold, kAvailable
};

inline const char* ps4_drive_gate_name(Ps4DriveGate gate) {
    switch (gate) {
        case Ps4DriveGate::kRvizSelected: return "rviz-selected";
        case Ps4DriveGate::kAutoLocked: return "rviz-auto-locked";
        case Ps4DriveGate::kHardwareInterlock: return "hardware-interlock";
        case Ps4DriveGate::kReceiverUnavailable: return "receiver-unavailable";
        case Ps4DriveGate::kPacketNotFresh: return "packet-not-fresh";
        case Ps4DriveGate::kStopRequested: return "stop-requested";
        case Ps4DriveGate::kAwaitingNeutral: return "awaiting-neutral-packet";
        case Ps4DriveGate::kScanMissing: return "scan-missing";
        case Ps4DriveGate::kScanInvalid: return "scan-invalid";
        case Ps4DriveGate::kScanStale: return "scan-stale";
        case Ps4DriveGate::kProximityHold: return "proximity-hold";
        case Ps4DriveGate::kAvailable: return "available";
        case Ps4DriveGate::kUnknown: return "unknown";
    }
    return "unknown";
}

struct TelemetrySnapshot {
    Ps4DriveGate ps4_drive_gate = Ps4DriveGate::kUnknown;
    uint32_t captured_at_us = 0;
    uint32_t control_cycle_us = 0;
    uint32_t control_max_cycle_us = 0;
    uint32_t control_deadline_misses = 0;
    bool stale = true;
    // Current-cycle interlock, separate from the cumulative diagnostic count.
    bool control_deadline_ok = false;
    EncoderStartAssistState encoder_start_assist_state =
        EncoderStartAssistState::kDisabled;
    float encoder_start_assist_duty_floor = 0.0f;
    bool encoder_start_assist_stalled = false;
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
    Ps4MapResult teleop{};
    RemoteStatus remote{};
    bool ps4_active = false;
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

// Consumers must not advertise a live control task from an old snapshot.
// Keep commanded duties as history: stale telemetry cannot prove a stop.
inline TelemetrySnapshot telemetry_snapshot_for_read(TelemetrySnapshot snapshot,
                                                      uint32_t now_us) {
    snapshot.stale = now_us - snapshot.captured_at_us >= 250000u;
    if (snapshot.stale) {
        snapshot.ps4_drive_gate = Ps4DriveGate::kUnknown;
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
