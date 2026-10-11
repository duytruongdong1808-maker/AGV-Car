#pragma once

#ifdef ARDUINO

#include <Arduino.h>

#include "calibration/calibration.h"
#include "control_loop/control_loop.h"
#include "diagnostic_console.h"
#include "odometry/odometry.h"
#include "orc_hardware.h"
#include "resource_monitor.h"
#include "control_loop/runtime_state.h"
#include "control_loop/runtime_policy.h"
#include "telemetry.h"
#include "teleop/conveyor_control.h"
#include "teleop/gesture_lease.h"
#include "teleop/ps4_mapper.h"

class FirmwareRuntime final : public IDiagnosticActions {
public:
    FirmwareRuntime(OrcHardware& hardware, ControlLoop& control_loop,
                    Odometry& odometry, Ps4Mapper& mapper,
                    GestureLease& gesture_lease,
                    TelemetryReporter& telemetry, ICalibrationStore& store,
                    Stream& serial, bool drive_calibration_valid,
                    bool diagnostic_mode,
                    uint32_t control_frequency_hz);

    void setup();
    void loop();
    void set_loop_watchdog_ready(bool ready) { loop_watchdog_ready_ = ready; }
    const TelemetrySnapshot& latest_snapshot() const { return latest_snapshot_; }

    // IDiagnosticActions
    void diagnostic_help(Print& out) override;
    void diagnostic_status(Print& out) override;
    void diagnostic_reset_encoders(Print& out) override;
    void diagnostic_accept_baseline(Print& out) override;
    void diagnostic_sample_gyro_bias(Print& out) override;
    void diagnostic_save_calibration(Print& out) override;
    void diagnostic_stall_loop_for_watchdog(Print& out) override;

private:
    void update_odometry(uint32_t now_us, const OrcHardwareSample& sample);
    TelemetrySnapshot make_snapshot(StopReason reason) const;
    void print_boot_status();

    OrcHardware& hardware_;
    ControlLoop& control_loop_;
    Odometry& odometry_;
    Ps4Mapper& mapper_;
    ConveyorControl conveyor_control_;
    GestureLease& gesture_lease_;
    TelemetryReporter& telemetry_;
    ICalibrationStore& calibration_store_;
    Stream& serial_;
    DiagnosticConsole diagnostic_console_;
    ResourceMonitor resource_monitor_;

    const bool drive_calibration_valid_;
    const bool diagnostic_mode_;
    ControlTickScheduler tick_scheduler_;

    RuntimeStateMachine state_machine_;
    RuntimeState state_ = RuntimeState::kCalibrationLocked;
    RuntimeFault fault_ = RuntimeFault::kCalibration;
    RuntimeHeartbeat heartbeat_{250000};
    Ps4MapResult last_teleop_{};
    OrcHardwareSample last_sample_{};
    uint32_t last_sensor_us_ = 0;
    uint32_t last_status_us_ = 0;
    bool last_heartbeat_alive_ = true;
    bool loop_watchdog_ready_ = false;
    TelemetrySnapshot latest_snapshot_{};
};

#endif  // ARDUINO
