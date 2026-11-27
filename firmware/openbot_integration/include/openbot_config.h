#pragma once

#include <cstdint>

namespace openbot_config {

// Yolo Uno hardware bus. The four values below are logical Motor Driver V2
// ports, not ESP32 PWM pins; all motor traffic goes over I2C.
constexpr int kI2cSdaPin = 11;
constexpr int kI2cSclPin = 12;
constexpr uint32_t kI2cFrequencyHz = 100000;
constexpr uint8_t kMotorDriverAddress = 0x54;
constexpr uint8_t kPs4ReceiverAddress = 0x55;
constexpr uint8_t kHubRgbLedPin = 45;
constexpr uint8_t kModeLedBrightness = 64;

constexpr uint8_t kFrontLeftPort = 0x01;   // M1
constexpr uint8_t kFrontRightPort = 0x02;  // M2
constexpr uint8_t kRearLeftPort = 0x10;    // E1, encoder-equipped
constexpr uint8_t kRearRightPort = 0x20;   // E2, encoder-equipped
constexpr uint8_t kAllWheelPorts =
    kFrontLeftPort | kFrontRightPort | kRearLeftPort | kRearRightPort;

// Measured motor signs in esp32_mecanum_controller/include/hardware_map.h.
// Wheel order is FL, FR, RL, RR. Keep these synchronized with that file.
constexpr int8_t kFrontLeftDirection = 1;
constexpr int8_t kFrontRightDirection = -1;
constexpr int8_t kRearLeftDirection = -1;
constexpr int8_t kRearRightDirection = 1;

constexpr int kOpenBotFullScale = 255;
constexpr int kMotorFullScalePercent = 100;
constexpr uint32_t kDefaultHeartbeatTimeoutMs = 750;
constexpr uint32_t kMinimumHeartbeatTimeoutMs = 100;
constexpr uint32_t kMaximumHeartbeatTimeoutMs = 5000;
constexpr uint32_t kDriverRetryIntervalMs = 1000;
constexpr uint32_t kReceiverPollIntervalMs = 20;
constexpr uint32_t kReceiverPacketGraceMs = 125;
constexpr int kReceiverTurnDeadzonePercent = 12;
// The OpenBot person tracker produces small left/right differences near the
// image centre. A smaller phone steering deadzone keeps it responsive.
constexpr int kPhoneTurnDeadzonePercent = 5;
constexpr uint32_t kMinimumTelemetryIntervalMs = 100;
constexpr uint32_t kModeLedRefreshIntervalMs = 1000;
constexpr uint32_t kDefaultVoltageIntervalMs = 1000;
constexpr char kFirmwareVersion[] = "orc-openbot-1.2.1";

// OpenBot-compatible metadata. The Motor Driver V2 measures pack voltage.
constexpr char kRobotType[] = "DIY";
constexpr float kVoltageMin = 2.50f;
constexpr float kVoltageLow = 9.00f;
constexpr float kVoltageMax = 12.60f;

// Rounded common scale and measured polarity from the primary firmware's
// vehicle_measurements.h. RPM remains display telemetry, not closed-loop control.
constexpr float kEncoderTicksPerWheelRevolution = 1498.0f;
constexpr int8_t kRearLeftEncoderDirection = -1;
constexpr int8_t kRearRightEncoderDirection = 1;

}  // namespace openbot_config
