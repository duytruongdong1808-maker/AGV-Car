#pragma once

#include "control_loop/control_loop.h"
#include "odometry/odometry.h"
#include "control_loop/runtime_state.h"
#include "diagnostic/resource_metrics.h"
#include "teleop/ps4_mapper.h"

struct TelemetrySnapshot {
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
    bool loop_watchdog_ready = false;
    bool gesture_armed = false;
    bool gesture_camera_mode = false;
    uint8_t gesture_finger_count = 0;

    float battery_v = 0.0f;
    float gesture_vx = 0.0f;
    Ps4MapResult teleop{};
    float motor_duty[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    int conveyor_percent = 0;
    OdometryTelemetry odometry{};
    ResourceTelemetry resources{};
};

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
