#include <Arduino.h>
#include <Wire.h>

#include <MotorDrivers.h>

#include <algorithm>
#include <cmath>

#include "openbot_config.h"
#include "openbot_protocol.h"

using ohstem::robotics::MotorDriverV2;

namespace {

MotorDriverV2 motor_driver(Wire, openbot_config::kMotorDriverAddress);
openbot_protocol::Parser protocol_parser;

bool driver_ready = false;
bool heartbeat_active = false;
uint32_t heartbeat_timeout_ms = openbot_config::kDefaultHeartbeatTimeoutMs;
uint32_t last_heartbeat_ms = 0;
uint32_t last_driver_attempt_ms = 0;
uint32_t voltage_interval_ms = 0;
uint32_t wheel_interval_ms = 0;
uint32_t last_voltage_report_ms = 0;
uint32_t last_wheel_report_ms = 0;
uint32_t last_status_report_ms = 0;
uint32_t valid_command_count = 0;
uint32_t invalid_command_count = 0;
int last_left_command = 0;
int last_right_command = 0;

int clamp_value(int value, int minimum, int maximum) {
    return std::max(minimum, std::min(value, maximum));
}

uint32_t clamp_interval(int value, uint32_t minimum, uint32_t maximum) {
    if (value <= 0) return 0;
    return static_cast<uint32_t>(clamp_value(
        value, static_cast<int>(minimum), static_cast<int>(maximum)));
}

int openbot_to_percent(int command) {
    command = clamp_value(command, -openbot_config::kOpenBotFullScale,
                          openbot_config::kOpenBotFullScale);
    return static_cast<int>(std::lround(
        static_cast<float>(command) *
        openbot_config::kMotorFullScalePercent /
        openbot_config::kOpenBotFullScale));
}

void stop_motors() {
    if (driver_ready) {
        motor_driver.stop(openbot_config::kAllWheelPorts);
        if (!motor_driver.communicationOk()) driver_ready = false;
    }
}

void mark_driver_lost() {
    stop_motors();
    driver_ready = false;
    heartbeat_active = false;
    last_driver_attempt_ms = millis();
}

void apply_openbot_control(int left, int right) {
    last_left_command = clamp_value(
        left, -openbot_config::kOpenBotFullScale,
        openbot_config::kOpenBotFullScale);
    last_right_command = clamp_value(
        right, -openbot_config::kOpenBotFullScale,
        openbot_config::kOpenBotFullScale);

    if (!driver_ready || !heartbeat_active) {
        stop_motors();
        return;
    }

    const int left_percent = openbot_to_percent(left);
    const int right_percent = openbot_to_percent(right);

    motor_driver.setMotors(openbot_config::kFrontLeftPort,
                           left_percent *
                               openbot_config::kFrontLeftDirection);
    if (!motor_driver.communicationOk()) {
        mark_driver_lost();
        return;
    }

    motor_driver.setMotors(openbot_config::kRearLeftPort,
                           left_percent * openbot_config::kRearLeftDirection);
    if (!motor_driver.communicationOk()) {
        mark_driver_lost();
        return;
    }

    motor_driver.setMotors(openbot_config::kFrontRightPort,
                           right_percent *
                               openbot_config::kFrontRightDirection);
    if (!motor_driver.communicationOk()) {
        mark_driver_lost();
        return;
    }

    motor_driver.setMotors(openbot_config::kRearRightPort,
                           right_percent *
                               openbot_config::kRearRightDirection);
    if (!motor_driver.communicationOk()) {
        mark_driver_lost();
        return;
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
                stop_motors();
            } else {
                last_heartbeat_ms = now;
                heartbeat_active = true;
            }
            break;
        case CommandType::kVoltageRate:
            ++valid_command_count;
            configure_voltage_reporting(command.first);
            last_voltage_report_ms = now;
            break;
        case CommandType::kWheelRate:
            ++valid_command_count;
            wheel_interval_ms = clamp_interval(
                command.first, openbot_config::kMinimumTelemetryIntervalMs,
                60000);
            last_wheel_report_ms = now;
            break;
        case CommandType::kInvalid:
            ++invalid_command_count;
            // A malformed control stream is treated as a safety event.
            stop_motors();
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
    Serial.print(" heartbeat=");
    Serial.print(heartbeat_active ? "active" : "inactive");
    Serial.print(" gate=");
    Serial.print(driver_ready && heartbeat_active ? "open" : "closed");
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

void service_status(uint32_t now) {
    if (static_cast<uint32_t>(now - last_status_report_ms) <
        openbot_config::kStatusReportIntervalMs) {
        return;
    }
    last_status_report_ms = now;
    send_status(now);
}

void service_serial() {
    while (Serial.available() > 0) {
        openbot_protocol::Command command;
        if (protocol_parser.feed(static_cast<char>(Serial.read()), command)) {
            handle_command(command);
        }
    }
}

void service_heartbeat(uint32_t now) {
    if (heartbeat_active &&
        static_cast<uint32_t>(now - last_heartbeat_ms) >=
            heartbeat_timeout_ms) {
        heartbeat_active = false;
        stop_motors();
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
    heartbeat_active = false;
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
    Wire.begin(openbot_config::kI2cSdaPin, openbot_config::kI2cSclPin,
               openbot_config::kI2cFrequencyHz);

    driver_ready = motor_driver.begin() && motor_driver.communicationOk();
    last_driver_attempt_ms = millis();
    Serial.print("#OBBOOT version=");
    Serial.print(openbot_config::kFirmwareVersion);
    Serial.print(" driver=");
    Serial.println(driver_ready ? "ok" : "missing");
}

void loop() {
    service_serial();
    const uint32_t now = millis();
    service_heartbeat(now);
    service_driver_reconnect(now);
    service_telemetry(now);
    service_status(now);
    delay(1);
}
