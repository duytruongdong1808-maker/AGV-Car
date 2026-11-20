#ifdef ARDUINO

#include "app/firmware_runtime.h"

#include <esp_timer.h>

#include "hardware_map.h"

FirmwareRuntime::FirmwareRuntime(OrcHardware& hardware, ControlLoop& control_loop,
                                 Odometry& odometry, Ps4Mapper& mapper,
                                 const ITelemetrySource& telemetry,
                                 ICalibrationStore& store, Stream& serial,
                                 bool drive_calibration_valid, bool diagnostic_mode)
    : hardware_(hardware), odometry_(odometry), telemetry_(telemetry),
      calibration_store_(store), serial_(serial), diagnostic_console_(serial, *this),
      drive_calibration_valid_(drive_calibration_valid), diagnostic_mode_(diagnostic_mode),
      controller_(hardware.motors(), hardware.conveyor(), control_loop, odometry,
                  mapper, drive_calibration_valid, diagnostic_mode) {}

void FirmwareRuntime::setup() {
    hardware_.begin(micros());
    controller_.begin(micros());
    print_boot_status();
    if (diagnostic_mode_) diagnostic_console_.print_help();
}

void FirmwareRuntime::step(RemoteChannel& channel, bool wake_late,
                           const proximity::Scan* proximity) {
    cycle_started_us_ = micros();
    latest_hardware_sample_ = hardware_.poll(cycle_started_us_);
    const ControlCycleInput input{
        cycle_started_us_, micros(), latest_hardware_sample_, hardware_.status(),
        control_watchdog_ready_, wake_late, []() -> uint32_t { return micros(); },
        channel.take(), []() -> uint64_t { return esp_timer_get_time() / 1000; }, proximity};
    controller_.step(input);
    if (diagnostic_mode_) diagnostic_console_.poll();
}

void FirmwareRuntime::finish_cycle(uint32_t skipped_periods) {
    controller_.finish(ControlCycleEnd{
        micros(), skipped_periods, hardware_.motor_io_faulted(),
        []() -> uint32_t { return micros(); }});
    if (hardware_.motor_io_faulted()) hardware_.report_motor_io_failure(micros());
}

void FirmwareRuntime::watchdog_feed_failed() {
    control_watchdog_ready_ = false;
    controller_.watchdog_failure(micros(), []() -> uint32_t { return micros(); });
    if (hardware_.motor_io_faulted()) hardware_.report_motor_io_failure(micros());
}

void FirmwareRuntime::print_boot_status() {
    serial_.println("\n=== ORC PlatformIO hardware-ready runtime ===");
    serial_.print("Motor Driver V2: ");
    serial_.println(hardware_.status().motor_driver_ready ? "ready" : "missing");
    serial_.print("PS4 receiver: ");
    serial_.println(hardware_.status().ps4_receiver_ready ? "ready" : "missing");
    serial_.print("MPU6050: ");
    serial_.println(hardware_.status().imu_ready ? "ready" : "initializing (nonblocking)");
    serial_.print("Control task watchdog: ");
    serial_.println(control_watchdog_ready_ ? "ready (5 s TWDT)" : "UNAVAILABLE: drive locked");
    serial_.print("Drive calibration: ");
    serial_.println(drive_calibration_valid_ ? "ready" : "LOCKED: measured values missing");
    serial_.print("Odometry calibration: ");
    serial_.println(odometry_.calibration_valid()
                        ? "ready"
                        : "not ready: measure geometry, polarities and gyro bias");
    if (!drive_calibration_valid_) {
        serial_.println("SAFETY: all drive motors remain disabled until vehicle_measurements.h contains real measurements.");
    }
}

void FirmwareRuntime::diagnostic_help(Print& out) {
    out.println("Diagnostic commands (never drive motors):");
    out.println("  HELP                  this help");
    out.println("  STATUS                raw ticks, deltas, gyro and state");
    out.println("  RESET_ENCODERS        zero Motor Driver V2 E1/E2 counters");
    out.println("  BASELINE              accept current E1/E2 as odometry baseline");
    out.println("  GYRO_BIAS             sample stationary gyro-z readings");
    out.println("  SAVE_CALIBRATION CONFIRM  validate and save a versioned record");
    out.println("  WDT_STALL             diagnostic-only 6 s orc_control task watchdog test");
    out.println("No command writes source; motor output remains disabled.");
}

void FirmwareRuntime::diagnostic_status(Print& out) {
    TelemetryReporter status(out);
    TelemetrySnapshot snapshot = controller_.snapshot();
    snapshot.resources = telemetry_.read_snapshot(micros()).resources;
    status.print(snapshot);
}

void FirmwareRuntime::diagnostic_reset_encoders(Print& out) {
    hardware_.stop_all();
    if (!hardware_.reset_encoders()) {
        out.println("Encoder reset failed: Motor Driver V2 unavailable.");
        return;
    }
    diagnostic_accept_baseline(out);
}

void FirmwareRuntime::diagnostic_accept_baseline(Print& out) {
    int32_t e1 = 0;
    int32_t e2 = 0;
    if (!hardware_.read_encoder_pair(e1, e2)) {
        out.println("Baseline failed: Motor Driver V2 unavailable.");
        return;
    }
    odometry_.reset_tick_baseline(e1, e2);
    controller_.set_sensor_baseline_time(micros());
    out.print("Baseline accepted: E1=");
    out.print(e1);
    out.print(" E2=");
    out.println(e2);
}

void FirmwareRuntime::diagnostic_sample_gyro_bias(Print& out) {
    if (!hardware_.status().imu_ready) {
        out.println("MPU6050 unavailable; gyro calibration skipped.");
        return;
    }

    GyroBiasAccumulator accumulator;
    constexpr int kSamples = 100;
    for (int i = 0; i < kSamples; ++i) {
        float gyro_z = 0.0f;
        if (hardware_.read_gyro_z_sensor_radps(gyro_z)) accumulator.add(gyro_z);
        delay(10);
    }
    const GyroBiasEstimate estimate = accumulator.estimate();
    if (!estimate.valid) {
        out.println("No valid gyro samples; no bias suggestion available.");
        return;
    }
    out.print("Suggested sensor-frame gyro_z_bias_radps=");
    out.print(estimate.mean_radps, 8);
    out.print(" stddev=");
    out.print(estimate.standard_deviation_radps, 8);
    out.print(" samples=");
    out.println(estimate.sample_count);
    out.println("Do not copy this value until the chassis was stationary and the axis was verified.");
}

void FirmwareRuntime::diagnostic_save_calibration(Print& out) {
    if (!odometry_.calibration_valid()) {
        out.println("Calibration record rejected: measured values/polarities/bias are incomplete.");
        return;
    }
    const CalibrationRecord record = make_calibration_record(odometry_.calibration());
    if (calibration_store_.save(record)) {
        out.println("Calibration record validated and saved to the injected store.");
        out.println("Persistent ESP32 NVS backend is not enabled in this build.");
    } else {
        out.println("Calibration record rejected by version/checksum validation.");
    }
}

void FirmwareRuntime::diagnostic_stall_control_for_watchdog(Print& out) {
    if (!diagnostic_mode_) {
        out.println("WDT_STALL is only available in diagnostic firmware.");
        return;
    }
    hardware_.stop_all();
    out.println("Blocking orc_control task for 6 seconds; a 5-second TWDT reset is expected.");
    delay(6000);
    out.println("WDT_STALL returned: task watchdog did not reset the hub.");
}

#endif  // ARDUINO
