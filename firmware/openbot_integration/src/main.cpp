#include <Arduino.h>
#include <Wire.h>

#include <MotorDrivers.h>
#include <Gamepad.h>

#include <algorithm>
#include <cmath>

#include "openbot_config.h"
#include "openbot_drive.h"
#include "openbot_protocol.h"
#include "telemetry.h"

using ohstem::robotics::MotorDriverV2;
using ohstem::robotics::PS4GamepadReceiver;
using ohstem::robotics::Gamepad;

namespace {

MotorDriverV2 motor_driver(Wire, openbot_config::kMotorDriverAddress);
PS4GamepadReceiver controller_receiver(Wire,
                                       openbot_config::kPs4ReceiverAddress);
Gamepad controller_gamepad(&controller_receiver);
openbot_protocol::Parser protocol_parser;
OpenBotTelemetryReporter telemetry_reporter(Serial);

enum class DriveMode { kReceiver, kOpenBot };
DriveMode drive_mode = DriveMode::kReceiver;
bool driver_ready = false;
bool receiver_ready = false;
bool controller_connected = false;
bool b_was_pressed = false;
bool heartbeat_active = false;
bool motors_stopped = true;
uint32_t heartbeat_timeout_ms = openbot_config::kDefaultHeartbeatTimeoutMs;
uint32_t last_heartbeat_ms = 0;
uint32_t last_driver_attempt_ms = 0;
uint32_t last_receiver_attempt_ms = 0;
uint32_t last_receiver_poll_ms = 0;
uint32_t last_receiver_packet_ms = 0;
uint32_t voltage_interval_ms = openbot_config::kDefaultVoltageIntervalMs;
uint32_t wheel_interval_ms = 0;
uint32_t last_voltage_report_ms = 0;
uint32_t last_wheel_report_ms = 0;
uint32_t last_mode_led_ms = 0;
uint32_t valid_command_count = 0;
uint32_t invalid_command_count = 0;
int last_left_command = 0;
int last_right_command = 0;
int last_receiver_left_x = 0;
int last_receiver_left_y = 0;
openbot_drive::WheelCommand last_wheel_command{};
int32_t last_e1_raw = 0;
int32_t last_e2_raw = 0;
bool have_encoder_baseline = false;

float pulses_per_second_to_rpm(int16_t pulses_per_second, int8_t direction);
void send_diagnostics(uint32_t now);

int clamp_value(int value, int minimum, int maximum) {
    return std::max(minimum, std::min(value, maximum));
}

uint32_t clamp_interval(int value, uint32_t minimum, uint32_t maximum) {
    if (value <= 0) return 0;
    return static_cast<uint32_t>(clamp_value(
        value, static_cast<int>(minimum), static_cast<int>(maximum)));
}

void stop_motors() {
    if (driver_ready && !motors_stopped) {
        motor_driver.stop(openbot_config::kAllWheelPorts);
        if (!motor_driver.communicationOk()) driver_ready = false;
    }
    motors_stopped = true;
    last_wheel_command = {};
}

void mark_driver_lost() {
    stop_motors();
    driver_ready = false;
    heartbeat_active = false;
    have_encoder_baseline = false;
    last_driver_attempt_ms = millis();
}

void apply_wheel_command(const openbot_drive::WheelCommand& wheels) {
    if (!driver_ready) {
        stop_motors();
        return;
    }
    if (wheels.front_left == 0 && wheels.front_right == 0 &&
        wheels.rear_left == 0 && wheels.rear_right == 0) {
        stop_motors();
        return;
    }

    motors_stopped = false;

    motor_driver.setMotors(openbot_config::kFrontLeftPort,
                           wheels.front_left *
                               openbot_config::kFrontLeftDirection);
    if (!motor_driver.communicationOk()) {
        mark_driver_lost();
        return;
    }

    motor_driver.setMotors(openbot_config::kRearLeftPort,
                           wheels.rear_left * openbot_config::kRearLeftDirection);
    if (!motor_driver.communicationOk()) {
        mark_driver_lost();
        return;
    }

    motor_driver.setMotors(openbot_config::kFrontRightPort,
                           wheels.front_right *
                               openbot_config::kFrontRightDirection);
    if (!motor_driver.communicationOk()) {
        mark_driver_lost();
        return;
    }

    motor_driver.setMotors(openbot_config::kRearRightPort,
                           wheels.rear_right *
                               openbot_config::kRearRightDirection);
    if (!motor_driver.communicationOk()) {
        mark_driver_lost();
        return;
    }
    last_wheel_command = wheels;
}

void set_mode_led() {
    // Keep the configured hub NeoPixel pin aligned with the board variant.
    // physical pin assertion here so a changed board definition fails loudly.
    static_assert(openbot_config::kHubRgbLedPin == PIN_NEOPIXEL,
                  "ORC hub RGB pin differs from the board variant");
    if (drive_mode == DriveMode::kOpenBot) {
        neopixelWrite(PIN_NEOPIXEL,
                      openbot_config::kModeLedBrightness, 0, 0);
    } else {
        neopixelWrite(PIN_NEOPIXEL, 0,
                      openbot_config::kModeLedBrightness, 0);
    }
    last_mode_led_ms = millis();
}

void service_mode_led(uint32_t now) {
    // Retry after power-up in case the NeoPixel was not yet powered when the
    // first colour was sent.
    if (static_cast<uint32_t>(now - last_mode_led_ms) >=
        openbot_config::kModeLedRefreshIntervalMs) {
        set_mode_led();
    }
}

void toggle_drive_mode() {
    stop_motors();
    drive_mode = drive_mode == DriveMode::kReceiver
                     ? DriveMode::kOpenBot
                     : DriveMode::kReceiver;
    // A control command from the old mode must never cross the handoff.
    heartbeat_active = false;
    last_left_command = 0;
    last_right_command = 0;
    set_mode_led();
}

void service_receiver(uint32_t now) {
    if (!receiver_ready) {
        controller_connected = false;
        last_receiver_left_x = 0;
        last_receiver_left_y = 0;
        if (drive_mode == DriveMode::kReceiver) stop_motors();
        if (static_cast<uint32_t>(now - last_receiver_attempt_ms) >=
            openbot_config::kDriverRetryIntervalMs) {
            last_receiver_attempt_ms = now;
            receiver_ready = controller_receiver.begin();
            controller_gamepad.attachReceiver(
                receiver_ready ? &controller_receiver : nullptr);
            last_receiver_packet_ms = 0;
        }
        return;
    }
    if (static_cast<uint32_t>(now - last_receiver_poll_ms) <
        openbot_config::kReceiverPollIntervalMs) {
        return;
    }
    last_receiver_poll_ms = now;

    // Match the primary firmware: Gamepad::update() accepts only a full,
    // connected receiver packet, while the raw receiver remains available
    // for PS4_BYTES / PS4_STATUS diagnostics.
    const bool packet_valid = controller_gamepad.update();
    if (!controller_receiver.isReceiverPresent()) {
        receiver_ready = false;
        b_was_pressed = false;
        controller_gamepad.attachReceiver(nullptr);
    }
    if (packet_valid) {
        controller_connected = true;
        last_receiver_packet_ms = now;
        const auto& state = controller_gamepad.state();
        last_receiver_left_x = state.leftX;
        last_receiver_left_y = state.leftY;
        const bool b_pressed = state.circle;  // B on the OhStem controller.
        if (b_pressed && !b_was_pressed) toggle_drive_mode();
        b_was_pressed = b_pressed;
        if (drive_mode == DriveMode::kReceiver && !b_pressed) {
            apply_wheel_command(openbot_drive::from_receiver(
                state.leftX, state.leftY));
        }
    } else if (static_cast<uint32_t>(now - last_receiver_packet_ms) >
               openbot_config::kReceiverPacketGraceMs) {
        controller_connected = false;
        b_was_pressed = false;
        last_receiver_left_x = 0;
        last_receiver_left_y = 0;
        if (drive_mode == DriveMode::kReceiver) stop_motors();
    }
}

void apply_openbot_control(int left, int right) {
    last_left_command = clamp_value(
        left, -openbot_config::kOpenBotFullScale,
        openbot_config::kOpenBotFullScale);
    last_right_command = clamp_value(
        right, -openbot_config::kOpenBotFullScale,
        openbot_config::kOpenBotFullScale);
    if (drive_mode == DriveMode::kOpenBot && heartbeat_active) {
        apply_wheel_command(openbot_drive::from_openbot(left, right));
    }
}

void send_features() {
    Serial.print('f');
    Serial.print(openbot_config::kRobotType);
    Serial.println(":v:wb:");
}

void configure_voltage_reporting(int requested_interval) {
    voltage_interval_ms = clamp_interval(
        requested_interval, openbot_config::kMinimumTelemetryIntervalMs, 60000);
    Serial.print("vmin:");
    Serial.println(openbot_config::kVoltageMin, 2);
    Serial.print("vlow:");
    Serial.println(openbot_config::kVoltageLow, 2);
    Serial.print("vmax:");
    Serial.println(openbot_config::kVoltageMax, 2);
}

void handle_command(const openbot_protocol::Command& command) {
    using openbot_protocol::CommandType;
    const uint32_t now = millis();

    switch (command.type) {
        case CommandType::kControl:
            ++valid_command_count;
            apply_openbot_control(command.first, command.second);
            break;
        case CommandType::kFeatures:
            ++valid_command_count;
            send_features();
            break;
        case CommandType::kHeartbeat:
            ++valid_command_count;
            heartbeat_timeout_ms = clamp_interval(
                command.first, openbot_config::kMinimumHeartbeatTimeoutMs,
                openbot_config::kMaximumHeartbeatTimeoutMs);
            if (heartbeat_timeout_ms == 0) {
                heartbeat_active = false;
                if (drive_mode == DriveMode::kOpenBot) stop_motors();
            } else {
                last_heartbeat_ms = now;
                heartbeat_active = true;
            }
            break;
        case CommandType::kVoltageRate:
            ++valid_command_count;
            configure_voltage_reporting(command.first);
            // The app requests v250 after f. Send its first sample in this
            // loop instead of waiting for another reporting interval.
            last_voltage_report_ms = voltage_interval_ms > 0
                                         ? now - voltage_interval_ms
                                         : now;
            break;
        case CommandType::kWheelRate:
            ++valid_command_count;
            wheel_interval_ms = clamp_interval(
                command.first, openbot_config::kMinimumTelemetryIntervalMs,
                60000);
            last_wheel_report_ms = now;
            break;
        case CommandType::kDiagnostics:
            ++valid_command_count;
            send_diagnostics(now);
            break;
        case CommandType::kInvalid:
            ++invalid_command_count;
            // A malformed control stream is treated as a safety event.
            if (drive_mode == DriveMode::kOpenBot) stop_motors();
            break;
        case CommandType::kUnsupported:
        case CommandType::kNone:
            break;
    }
}

void send_status(uint32_t now) {
    // '#' is not an OpenBot protocol header. The stock app safely ignores this
    // diagnostic line, while a serial terminal can display it directly.
    Serial.print("#OBSTAT version=");
    Serial.print(openbot_config::kFirmwareVersion);
    Serial.print(" uptime_ms=");
    Serial.print(now);
    Serial.print(" driver=");
    Serial.print(driver_ready ? "ok" : "missing");
    Serial.print(" mode=");
    Serial.print(drive_mode == DriveMode::kOpenBot ? "openbot" : "receiver");
    Serial.print(" receiver=");
    Serial.print(receiver_ready ? "ok" : "missing");
    Serial.print(" controller=");
    Serial.print(controller_connected ? "connected" : "disconnected");
    Serial.print(" heartbeat=");
    Serial.print(heartbeat_active ? "active" : "inactive");
    Serial.print(" gate=");
    Serial.print(driver_ready &&
                         (drive_mode == DriveMode::kReceiver
                              ? controller_connected
                              : heartbeat_active)
                     ? "open"
                     : "closed");
    Serial.print(" hb_age_ms=");
    if (heartbeat_active) {
        Serial.print(static_cast<uint32_t>(now - last_heartbeat_ms));
    } else {
        Serial.print("na");
    }
    Serial.print(" timeout_ms=");
    Serial.print(heartbeat_timeout_ms);
    Serial.print(" cmd=");
    Serial.print(last_left_command);
    Serial.print(',');
    Serial.print(last_right_command);
    Serial.print(" rx_ok=");
    Serial.print(valid_command_count);
    Serial.print(" rx_bad=");
    Serial.println(invalid_command_count);
}

void send_diagnostics(uint32_t now) {
    OpenBotTelemetrySnapshot snapshot;
    snapshot.uptime_ms = now;
    snapshot.mode = drive_mode == DriveMode::kOpenBot
                        ? OpenBotControlMode::kOpenBot
                        : OpenBotControlMode::kReceiver;
    snapshot.receiver_ready = receiver_ready;
    snapshot.controller_connected = controller_connected;
    snapshot.receiver_packet_bytes = controller_receiver.lastReadCount();
    snapshot.receiver_status = controller_receiver.rawStatus();
    snapshot.heartbeat_active = heartbeat_active;
    snapshot.heartbeat_age_ms = static_cast<uint32_t>(now - last_heartbeat_ms);
    snapshot.heartbeat_timeout_ms = heartbeat_timeout_ms;
    snapshot.receiver_left_x = last_receiver_left_x;
    snapshot.receiver_left_y = last_receiver_left_y;
    snapshot.phone_left = last_left_command;
    snapshot.phone_right = last_right_command;
    snapshot.valid_command_count = valid_command_count;
    snapshot.invalid_command_count = invalid_command_count;

    if (driver_ready) {
        const float battery_v = motor_driver.battery();
        const bool battery_ok = motor_driver.communicationOk();
        const int32_t e1_raw = battery_ok
                                   ? motor_driver.getEncoder(
                                         openbot_config::kRearLeftPort)
                                   : 0;
        const bool e1_ok = battery_ok && motor_driver.communicationOk();
        const int32_t e2_raw = e1_ok
                                   ? motor_driver.getEncoder(
                                         openbot_config::kRearRightPort)
                                   : 0;
        const bool e2_ok = e1_ok && motor_driver.communicationOk();
        const int16_t e1_pps = e2_ok
                                   ? motor_driver.getSpeed(
                                         openbot_config::kRearLeftPort)
                                   : 0;
        const bool e1_speed_ok = e2_ok && motor_driver.communicationOk();
        const int16_t e2_pps = e1_speed_ok
                                   ? motor_driver.getSpeed(
                                         openbot_config::kRearRightPort)
                                   : 0;
        const bool readings_ok =
            e1_speed_ok && motor_driver.communicationOk();
        if (readings_ok) {
            snapshot.driver_measurements_valid = true;
            snapshot.battery_v = battery_v;
            snapshot.e1_raw = e1_raw;
            snapshot.e2_raw = e2_raw;
            if (have_encoder_baseline) {
                // Unsigned subtraction also handles the encoder's 32-bit wrap.
                snapshot.e1_delta = static_cast<int32_t>(
                    static_cast<uint32_t>(e1_raw) -
                    static_cast<uint32_t>(last_e1_raw));
                snapshot.e2_delta = static_cast<int32_t>(
                    static_cast<uint32_t>(e2_raw) -
                    static_cast<uint32_t>(last_e2_raw));
            }
            last_e1_raw = e1_raw;
            last_e2_raw = e2_raw;
            have_encoder_baseline = true;
            snapshot.e1_rpm = pulses_per_second_to_rpm(
                e1_pps, openbot_config::kRearLeftEncoderDirection);
            snapshot.e2_rpm = pulses_per_second_to_rpm(
                e2_pps, openbot_config::kRearRightEncoderDirection);
        } else {
            mark_driver_lost();
        }
    }

    snapshot.driver_ready = driver_ready;
    snapshot.motors_stopped = motors_stopped;
    snapshot.logical_wheels = last_wheel_command;
    send_status(now);
    telemetry_reporter.print(snapshot);
}

void service_serial() {
    // Bound USB work so a busy Android stream cannot starve the 50 Hz
    // receiver poll and make a valid controller appear disconnected.
    constexpr int kMaxSerialBytesPerLoop = 128;
    int processed = 0;
    while (processed < kMaxSerialBytesPerLoop && Serial.available() > 0) {
        openbot_protocol::Command command;
        if (protocol_parser.feed(static_cast<char>(Serial.read()), command)) {
            handle_command(command);
        }
        ++processed;
    }
}

void service_heartbeat(uint32_t now) {
    if (heartbeat_active &&
        static_cast<uint32_t>(now - last_heartbeat_ms) >=
            heartbeat_timeout_ms) {
        heartbeat_active = false;
        if (drive_mode == DriveMode::kOpenBot) stop_motors();
    }
}

void service_driver_reconnect(uint32_t now) {
    if (driver_ready ||
        static_cast<uint32_t>(now - last_driver_attempt_ms) <
            openbot_config::kDriverRetryIntervalMs) {
        return;
    }

    last_driver_attempt_ms = now;
    driver_ready = motor_driver.begin() && motor_driver.communicationOk();
    motors_stopped = true;
    heartbeat_active = false;
    have_encoder_baseline = false;
}

float pulses_per_second_to_rpm(int16_t pulses_per_second, int8_t direction) {
    return static_cast<float>(pulses_per_second) * 60.0f * direction /
           openbot_config::kEncoderTicksPerWheelRevolution;
}

void service_telemetry(uint32_t now) {
    if (!driver_ready) return;

    if (voltage_interval_ms > 0 &&
        static_cast<uint32_t>(now - last_voltage_report_ms) >=
            voltage_interval_ms) {
        last_voltage_report_ms = now;
        const float voltage = motor_driver.battery();
        if (!motor_driver.communicationOk()) {
            mark_driver_lost();
            return;
        }
        Serial.print('v');
        Serial.println(voltage, 2);
    }

    if (wheel_interval_ms > 0 &&
        static_cast<uint32_t>(now - last_wheel_report_ms) >=
            wheel_interval_ms) {
        last_wheel_report_ms = now;
        const int16_t left_pps =
            motor_driver.getSpeed(openbot_config::kRearLeftPort);
        if (!motor_driver.communicationOk()) {
            mark_driver_lost();
            return;
        }
        const int16_t right_pps =
            motor_driver.getSpeed(openbot_config::kRearRightPort);
        if (!motor_driver.communicationOk()) {
            mark_driver_lost();
            return;
        }

        Serial.print('w');
        Serial.print(pulses_per_second_to_rpm(
                         left_pps, openbot_config::kRearLeftEncoderDirection),
                     1);
        Serial.print(',');
        Serial.println(pulses_per_second_to_rpm(
                           right_pps,
                           openbot_config::kRearRightEncoderDirection),
                       1);
    }
}

}  // namespace

void setup() {
    Serial.begin(115200);
    set_mode_led();
    // Same power-up settling time as esp32_mecanum_controller/src/main.cpp.
    // The separate PS4 receiver can otherwise be probed during startup.
    delay(500);
    Wire.begin(openbot_config::kI2cSdaPin, openbot_config::kI2cSclPin,
               openbot_config::kI2cFrequencyHz);

    driver_ready = motor_driver.begin() && motor_driver.communicationOk();
    motors_stopped = true;
    last_driver_attempt_ms = millis();
    last_receiver_attempt_ms = millis();
    receiver_ready = controller_receiver.begin();
    controller_gamepad.attachReceiver(receiver_ready ? &controller_receiver
                                                     : nullptr);
    Serial.print("#OBBOOT version=");
    Serial.print(openbot_config::kFirmwareVersion);
    Serial.print(" driver=");
    Serial.print(driver_ready ? "ok" : "missing");
    Serial.print(" receiver=");
    Serial.println(receiver_ready ? "ok" : "missing");
}

void loop() {
    service_serial();
    const uint32_t now = millis();
    service_heartbeat(now);
    service_driver_reconnect(now);
    service_receiver(now);
    service_mode_led(now);
    service_telemetry(now);
    delay(1);
}
