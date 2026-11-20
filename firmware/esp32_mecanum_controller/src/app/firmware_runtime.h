#pragma once

#ifdef ARDUINO

#include <Arduino.h>

#include "app/task_channels.h"
#include "calibration/calibration.h"
#include "control_loop/runtime_controller.h"
#include "console/diagnostic_console.h"
#include "drivers/orc_hardware.h"

// Platform integration. Normal steps do not print or manage scheduling.
// Diagnostic actions stay in the control task with outputs disabled.
class FirmwareRuntime final : public IDiagnosticActions {
public:
    FirmwareRuntime(OrcHardware& hardware, ControlLoop& control_loop,
                    Odometry& odometry, Ps4Mapper& mapper,
                    const ITelemetrySource& telemetry,
                    ICalibrationStore& store, Stream& serial,
                    bool drive_calibration_valid, bool diagnostic_mode);

    void setup();
    void step(RemoteChannel& channel, bool wake_late = false,
              const proximity::Scan* proximity = nullptr);
    void finish_cycle(uint32_t skipped_periods);
    void set_control_watchdog_ready(bool ready) { control_watchdog_ready_ = ready; }
    void watchdog_feed_failed();
    const TelemetrySnapshot& latest_snapshot() const { return controller_.snapshot(); }
    const OrcHardwareSample& latest_hardware_sample() const {
        return latest_hardware_sample_;
    }

    void diagnostic_help(Print& out) override;
    void diagnostic_status(Print& out) override;
    void diagnostic_reset_encoders(Print& out) override;
    void diagnostic_accept_baseline(Print& out) override;
    void diagnostic_sample_gyro_bias(Print& out) override;
    void diagnostic_save_calibration(Print& out) override;
    void diagnostic_stall_control_for_watchdog(Print& out) override;

private:
    void print_boot_status();
    OrcHardware& hardware_;
    Odometry& odometry_;
    const ITelemetrySource& telemetry_;
    ICalibrationStore& calibration_store_;
    Stream& serial_;
    DiagnosticConsole diagnostic_console_;
    const bool drive_calibration_valid_;
    const bool diagnostic_mode_;
    RuntimeController controller_;
    OrcHardwareSample latest_hardware_sample_{};
    uint32_t cycle_started_us_ = 0;
    bool control_watchdog_ready_ = false;
};

#endif  // ARDUINO
