#ifdef ARDUINO

#include "firmware_runtime.h"

#include <cmath>

#include "hardware_map.h"

namespace {

uint32_t period_from_frequency(uint32_t frequency_hz) {
    return frequency_hz == 0 ? 1000000u : 1000000u / frequency_hz;
}

}  // namespace

FirmwareRuntime::FirmwareRuntime(OrcHardware& hardware, ControlLoop& control_loop,
                                 Odometry& odometry, Ps4Mapper& mapper,
                                 GestureLease& gesture_lease,
                                 TelemetryReporter& telemetry,
                                 ICalibrationStore& store, Stream& serial,
                                 bool drive_calibration_valid,
                                 bool diagnostic_mode,
                                 uint32_t control_frequency_hz)
    : hardware_(hardware),
      control_loop_(control_loop),
      odometry_(odometry),
      mapper_(mapper),
      conveyor_control_(hardware.conveyor(), mapper),
      gesture_lease_(gesture_lease),
      telemetry_(telemetry),
      calibration_store_(store),
      serial_(serial),
      diagnostic_console_(serial, *this),
      drive_calibration_valid_(drive_calibration_valid),
      diagnostic_mode_(diagnostic_mode),
      tick_scheduler_(period_from_frequency(control_frequency_hz)) {}

void FirmwareRuntime::setup() {
    const uint32_t now_us = micros();
    hardware_.begin(now_us);
    resource_monitor_.begin(millis());
    heartbeat_.feed(now_us);
    tick_scheduler_.reset(now_us);
    print_boot_status();
    if (diagnostic_mode_) diagnostic_console_.print_help();
}

void FirmwareRuntime::update_odometry(uint32_t now_us,
                                      const OrcHardwareSample& sample) {
    if (!sample.encoder_sample_valid) {
        odometry_.invalidate_sample();
        return;
    }

    const float dt = last_sensor_us_ == 0
                         ? 0.0f
                         : static_cast<float>(now_us - last_sensor_us_) / 1000000.0f;
    last_sensor_us_ = now_us;
    odometry_.update_from_ticks(sample.raw_e1_ticks, sample.raw_e2_ticks,
                                sample.gyro_z_sensor_radps, dt,
                                sample.gyro_sample_valid);
}

void FirmwareRuntime::loop() {
    const uint32_t now_us = micros();
    if (!tick_scheduler_.due_and_advance(now_us)) return;
    resource_monitor_.update(millis());

    const bool heartbeat_was_alive = heartbeat_.alive(now_us);
    last_heartbeat_alive_ = heartbeat_was_alive;
    if (!heartbeat_was_alive) hardware_.stop_all();
    heartbeat_.feed(now_us);

    last_sample_ = hardware_.poll(now_us);
    update_odometry(now_us, last_sample_);

    StopReason reason = StopReason::kNeverCommanded;
    bool active_command = false;
    const OrcHardwareStatus& hw = hardware_.status();

    if (diagnostic_mode_) {
        gesture_lease_.stop();
        diagnostic_console_.poll();
        hardware_.stop_all();
        reason = StopReason::kDiagnosticMode;
    } else {
        if (!drive_calibration_valid_ || !hw.motor_driver_ready ||
            !hw.motor_driver_io_ok ||
            !heartbeat_was_alive || !loop_watchdog_ready_) {
            gesture_lease_.stop();
        }
        const bool ps4_command_live = last_sample_.gamepad_live &&
                                      hw.motor_driver_ready &&
                                      hw.motor_driver_io_ok &&
                                      heartbeat_was_alive &&
                                      loop_watchdog_ready_;
        bool gesture_command_live = false;
        if (hw.motor_driver_ready && hw.motor_driver_io_ok &&
            heartbeat_was_alive && loop_watchdog_ready_) {
            gesture_command_live = gesture_lease_.update(
                now_us, last_sample_.gamepad_live);
        }
        const bool command_link_live = ps4_command_live || gesture_command_live;
        control_loop_.set_agent_connected(command_link_live);
        if (ps4_command_live) {
            last_teleop_ = mapper_.map_with_details(
                last_sample_.gamepad.leftX, last_sample_.gamepad.leftY,
                last_sample_.gamepad.rightX);
            active_command = std::fabs(last_teleop_.twist.vx) > 1e-4f ||
                             std::fabs(last_teleop_.twist.vy) > 1e-4f ||
                             std::fabs(last_teleop_.twist.wz) > 1e-4f;
            control_loop_.on_command(last_teleop_.twist, now_us);
        } else if (gesture_command_live) {
            const TwistCmd& gesture = gesture_lease_.command();
            active_command = std::fabs(gesture.vx) > 1e-4f ||
                             std::fabs(gesture.vy) > 1e-4f ||
                             std::fabs(gesture.wz) > 1e-4f;
            control_loop_.on_command(gesture, now_us);
        }
        reason = control_loop_.update(now_us);
    }

    ConveyorInterlocks conveyor_interlocks;
    conveyor_interlocks.ps4_live = last_sample_.gamepad_live;
    conveyor_interlocks.motor_driver_ready = hw.motor_driver_ready;
    conveyor_interlocks.motor_driver_io_ok = hw.motor_driver_io_ok;
    conveyor_interlocks.motor_io_faulted = hardware_.motor_io_faulted();
    conveyor_interlocks.heartbeat_alive = heartbeat_was_alive;
    conveyor_interlocks.loop_watchdog_ready = loop_watchdog_ready_;
    conveyor_interlocks.diagnostic_mode = diagnostic_mode_;
    conveyor_control_.update(last_sample_.gamepad.leftTriggerAnalog,
                             last_sample_.gamepad.rightTriggerAnalog,
                             conveyor_interlocks);

    if (hardware_.motor_io_faulted()) {
        gesture_lease_.stop();
        hardware_.stop_all();
        hardware_.report_motor_io_failure(now_us);
        control_loop_.set_agent_connected(false);
        reason = StopReason::kMotorIoFailure;
    }

    RuntimeHealth health;
    health.motor_driver_ready = hw.motor_driver_ready && hw.motor_driver_io_ok;
    health.ps4_connected = last_sample_.gamepad_live;
    health.gesture_armed = gesture_lease_.armed();
    health.imu_ready = hw.imu_ready;
    health.odometry_degraded = !odometry_.is_ready();
    health.heartbeat_alive = heartbeat_was_alive;
    health.loop_watchdog_ready = loop_watchdog_ready_;
    state_ = state_machine_.update(diagnostic_mode_, drive_calibration_valid_,
                                   health, active_command &&
                                               reason == StopReason::kNone);
    fault_ = state_machine_.fault();
    latest_snapshot_ = make_snapshot(reason);

    if (now_us - last_status_us_ >= 1000000u) {
        last_status_us_ = now_us;
        telemetry_.print(latest_snapshot_);
    }
}

TelemetrySnapshot FirmwareRuntime::make_snapshot(StopReason reason) const {
    TelemetrySnapshot snapshot;
    snapshot.state = state_;
    snapshot.fault = fault_;
    snapshot.stop_reason = reason;
    snapshot.drive_calibration_ready = drive_calibration_valid_;
    snapshot.odometry_calibration_ready = odometry_.calibration_valid();
    snapshot.motor_driver_ready = hardware_.status().motor_driver_ready;
    snapshot.motor_driver_io_ok = hardware_.status().motor_driver_io_ok;
    snapshot.ps4_receiver_ready = hardware_.status().ps4_receiver_ready;
    snapshot.ps4_connected = last_sample_.gamepad_live;
    snapshot.ps4_packet_bytes = hardware_.status().ps4_packet_bytes;
    snapshot.ps4_status_byte = hardware_.status().ps4_status_byte;
    snapshot.imu_ready = hardware_.status().imu_ready;
    snapshot.heartbeat_alive = last_heartbeat_alive_ && heartbeat_.alive(micros());
    snapshot.loop_watchdog_ready = loop_watchdog_ready_;
    snapshot.gesture_armed = gesture_lease_.armed();
    snapshot.gesture_camera_mode =
        gesture_lease_.mode() == GestureLease::ControlMode::kCamera;
    snapshot.gesture_finger_count = gesture_lease_.finger_count();
    snapshot.gesture_vx = gesture_lease_.command().vx;
    snapshot.battery_v = hardware_.battery_voltage();
    snapshot.teleop = last_teleop_;
    for (int i = 0; i < 4; ++i) {
        snapshot.motor_duty[i] = hardware_.motors().get_commanded_duty(i);
    }
    snapshot.conveyor_percent = hardware_.conveyor().get_commanded_percent();
    snapshot.odometry = odometry_.telemetry();
    snapshot.resources = resource_monitor_.telemetry();
    return snapshot;
}

void FirmwareRuntime::print_boot_status() {
    serial_.println("\n=== ORC PlatformIO hardware-ready runtime ===");
    serial_.print("Motor Driver V2: ");
    serial_.println(hardware_.status().motor_driver_ready ? "ready" : "missing");
    serial_.print("PS4 receiver: ");
    serial_.println(hardware_.status().ps4_receiver_ready ? "ready" : "missing");
    serial_.print("MPU6050: ");
    serial_.println(hardware_.status().imu_ready ? "ready" : "missing");
    serial_.print("Loop task watchdog: ");
    serial_.println(loop_watchdog_ready_ ? "ready (5 s TWDT)" : "UNAVAILABLE: drive locked");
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
    out.println("  WDT_STALL             diagnostic-only 6 s loopTask watchdog test");
    out.println("No command writes source; motor output remains disabled.");
}

void FirmwareRuntime::diagnostic_status(Print& out) {
    (void)out;
    telemetry_.print(make_snapshot(StopReason::kDiagnosticMode));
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
    last_sensor_us_ = micros();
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

void FirmwareRuntime::diagnostic_stall_loop_for_watchdog(Print& out) {
    if (!diagnostic_mode_) {
        out.println("WDT_STALL is only available in diagnostic firmware.");
        return;
    }
    hardware_.stop_all();
    out.println("Blocking loopTask for 6 seconds; a 5-second TWDT reset is expected.");
    delay(6000);
    out.println("WDT_STALL returned: task watchdog did not reset the hub.");
}

#endif  // ARDUINO
