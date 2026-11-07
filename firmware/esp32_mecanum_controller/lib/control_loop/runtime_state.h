#pragma once

#include <cstdint>

enum class RuntimeState : uint8_t {
    kDiagnostic = 0,
    kCalibrationLocked,
    kReady,
    kDriving,
    kFaultDisconnected,
};

enum class RuntimeFault : uint8_t {
    kNone = 0,
    kCalibration,
    kMotorDriver,
    kCommandSourceUnavailable,
    kImuUnavailable,
    kOdometryDegraded,
    kHeartbeatExpired,
    kControlWatchdogUnavailable,
    kControlDeadlineMissed,
};

struct RuntimeHealth {
    bool motor_driver_ready = false;
    bool ps4_connected = false;
    bool gesture_armed = false;
    bool imu_ready = false;
    bool odometry_degraded = false;
    bool heartbeat_alive = true;
    bool control_watchdog_ready = true;
    bool control_deadline_ok = true;
};
inline const char* runtime_state_name(RuntimeState state) {
    switch (state) {
        case RuntimeState::kDiagnostic: return "diagnostic";
        case RuntimeState::kCalibrationLocked: return "calibration-locked";
        case RuntimeState::kReady: return "ready";
        case RuntimeState::kDriving: return "driving";
        case RuntimeState::kFaultDisconnected: return "fault/disconnected";
    }
    return "unknown";
}

inline const char* runtime_fault_name(RuntimeFault fault) {
    switch (fault) {
        case RuntimeFault::kNone: return "none";
        case RuntimeFault::kCalibration: return "calibration";
        case RuntimeFault::kMotorDriver: return "motor-driver";
        case RuntimeFault::kCommandSourceUnavailable:
            return "command-source-unavailable";
        case RuntimeFault::kImuUnavailable: return "imu-unavailable";
        case RuntimeFault::kOdometryDegraded: return "odometry-degraded";
        case RuntimeFault::kHeartbeatExpired: return "heartbeat-expired";
        case RuntimeFault::kControlWatchdogUnavailable:
            // Preserve the established telemetry fault string for clients.
            return "loop-watchdog-unavailable";
        case RuntimeFault::kControlDeadlineMissed:
            return "control-deadline-missed";
    }
    return "unknown";
}

// Pure state derivation keeps the observable lifecycle testable without
// Arduino, timers or hardware objects. A live PS4 or gesture source is ready,
// while a non-zero live command is driving. StopReason remains the detailed
// safety explanation printed alongside this coarse lifecycle state.
class RuntimeStateMachine {
public:
    RuntimeState update(bool diagnostic_mode, bool drive_safe,
                        const RuntimeHealth& health, bool active_command) {
        fault_ = RuntimeFault::kNone;
        if (diagnostic_mode) {
            state_ = RuntimeState::kDiagnostic;
        } else if (!drive_safe) {
            state_ = RuntimeState::kCalibrationLocked;
            fault_ = RuntimeFault::kCalibration;
        } else if (!health.motor_driver_ready) {
            state_ = RuntimeState::kFaultDisconnected;
            fault_ = RuntimeFault::kMotorDriver;
        } else if (!health.control_watchdog_ready) {
            state_ = RuntimeState::kFaultDisconnected;
            fault_ = RuntimeFault::kControlWatchdogUnavailable;
        } else if (!health.control_deadline_ok) {
            state_ = RuntimeState::kFaultDisconnected;
            fault_ = RuntimeFault::kControlDeadlineMissed;
        } else if (!health.ps4_connected && !health.gesture_armed) {
            state_ = RuntimeState::kFaultDisconnected;
            fault_ = RuntimeFault::kCommandSourceUnavailable;
        } else if (!health.heartbeat_alive) {
            state_ = RuntimeState::kFaultDisconnected;
            fault_ = RuntimeFault::kHeartbeatExpired;
        } else if (active_command) {
            state_ = RuntimeState::kDriving;
        } else {
            state_ = RuntimeState::kReady;
        }

        if (state_ != RuntimeState::kFaultDisconnected &&
            state_ != RuntimeState::kCalibrationLocked &&
            !health.imu_ready) {
            fault_ = RuntimeFault::kImuUnavailable;
        } else if (state_ != RuntimeState::kFaultDisconnected &&
                   state_ != RuntimeState::kCalibrationLocked &&
                   health.odometry_degraded) {
            fault_ = RuntimeFault::kOdometryDegraded;
        }
        return state_;
    }

    // Compatibility helper for small callers that only know PS4 liveness.
    RuntimeState update(bool diagnostic_mode, bool drive_safe,
                        bool gamepad_connected, bool active_command) {
        RuntimeHealth health;
        health.motor_driver_ready = drive_safe;
        health.ps4_connected = gamepad_connected;
        health.imu_ready = true;
        return update(diagnostic_mode, drive_safe, health, active_command);
    }

    RuntimeState state() const { return state_; }
    RuntimeFault fault() const { return fault_; }

private:
    RuntimeState state_ = RuntimeState::kCalibrationLocked;
    RuntimeFault fault_ = RuntimeFault::kCalibration;
};
