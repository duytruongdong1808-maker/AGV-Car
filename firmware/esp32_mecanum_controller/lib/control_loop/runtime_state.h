#pragma once

#include <cstdint>

enum class RuntimeState : uint8_t {
    kDiagnostic = 0,
    kCalibrationLocked,
    kReady,
    kDriving,
    kFaultDisconnected,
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

// Pure state derivation keeps the observable lifecycle testable without
// Arduino, timers or hardware objects.  A neutral live PS4 command is ready,
// while a non-zero live command is driving.  StopReason remains the detailed
// safety explanation printed alongside this coarse lifecycle state.
class RuntimeStateMachine {
public:
    RuntimeState update(bool diagnostic_mode, bool drive_safe,
                        bool gamepad_connected, bool active_command) {
        if (diagnostic_mode) {
            state_ = RuntimeState::kDiagnostic;
        } else if (!drive_safe) {
            state_ = RuntimeState::kCalibrationLocked;
        } else if (!gamepad_connected) {
            state_ = RuntimeState::kFaultDisconnected;
        } else if (active_command) {
            state_ = RuntimeState::kDriving;
        } else {
            state_ = RuntimeState::kReady;
        }
        return state_;
    }

    RuntimeState state() const { return state_; }

private:
    RuntimeState state_ = RuntimeState::kCalibrationLocked;
};
