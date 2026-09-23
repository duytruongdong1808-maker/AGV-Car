#pragma once

#include <cstdint>

namespace openbot_config {

// Yolo Uno hardware bus. The four values below are logical Motor Driver V2
// ports, not ESP32 PWM pins; all motor traffic goes over I2C.
constexpr int kI2cSdaPin = 11;
constexpr int kI2cSclPin = 12;
constexpr uint32_t kI2cFrequencyHz = 100000;
constexpr uint8_t kMotorDriverAddress = 0x54;

constexpr uint8_t kFrontLeftPort = 0x01;   // M1
constexpr uint8_t kFrontRightPort = 0x02;  // M2
constexpr uint8_t kRearLeftPort = 0x10;    // E1, encoder-equipped
constexpr uint8_t kRearRightPort = 0x20;   // E2, encoder-equipped
constexpr uint8_t kAllWheelPorts =
    kFrontLeftPort | kFrontRightPort | kRearLeftPort | kRearRightPort;

// Copied from the verified mapping in esp32_mecanum_controller. Change one
// sign only if that physical wheel spins opposite to the requested direction.
constexpr int8_t kFrontLeftDirection = -1;
constexpr int8_t kFrontRightDirection = -1;
constexpr int8_t kRearLeftDirection = -1;
constexpr int8_t kRearRightDirection = -1;

constexpr int kOpenBotFullScale = 255;
constexpr int kMotorFullScalePercent = 100;
constexpr uint32_t kDefaultHeartbeatTimeoutMs = 750;
constexpr uint32_t kMinimumHeartbeatTimeoutMs = 100;
constexpr uint32_t kMaximumHeartbeatTimeoutMs = 5000;
constexpr uint32_t kDriverRetryIntervalMs = 1000;
constexpr uint32_t kMinimumTelemetryIntervalMs = 100;
constexpr uint32_t kStatusReportIntervalMs = 5000;
constexpr char kFirmwareVersion[] = "orc-openbot-1.1.0";

// OpenBot-compatible metadata. The Motor Driver V2 measures pack voltage.
constexpr char kRobotType[] = "DIY";
constexpr float kVoltageMin = 2.50f;
constexpr float kVoltageLow = 9.00f;
constexpr float kVoltageMax = 12.60f;

// Nominal value inherited from the existing ORC/OpenBot notes: 11 encoder
// pulses, x4 quadrature, 34:1 gearbox. Calibrate this for accurate RPM.
constexpr float kEncoderTicksPerWheelRevolution = 11.0f * 4.0f * 34.0f;
constexpr int8_t kRearLeftEncoderDirection = 1;
constexpr int8_t kRearRightEncoderDirection = 1;

}  // namespace openbot_config
