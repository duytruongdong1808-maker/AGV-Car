#pragma once

#include <cstdint>

#include "vehicle_measurements.h"

// Motor Driver V2 ports are logical bitmasks. M1/M2/E1/E2 use I2C;
// the ORC hub's M3/M4 H-bridges also require local ESP32 PWM inputs.

namespace orc_profile {

constexpr int kI2cSdaPin = 11;
constexpr int kI2cSclPin = 12;
constexpr uint32_t kI2cFrequencyHz = 100000;

constexpr uint8_t kMotorDriverAddress = 0x54;
constexpr uint8_t kPs4ReceiverAddress = 0x55;
constexpr uint8_t kMpu6050Address0 = 0x68;
constexpr uint8_t kMpu6050Address1 = 0x69;

// OhStem mdv2.py: M3 uses D2/A3; M4 uses A7/A6. These are ESP32
// GPIO numbers, not Arduino digital pin labels. The vendored driver requires
// all four inputs to be configured before it enables either local motor.
constexpr int kM3In1Pin = 5;  // Yolo Uno D2
constexpr int kM3In2Pin = 4;  // Yolo Uno A3
constexpr int kM4In1Pin = 14;  // Yolo Uno A7
constexpr int kM4In2Pin = 13;  // Yolo Uno A6

constexpr int kLidarRxPin = 2;  // Grove A1, UART1 RX
constexpr int kLidarAltRxPin = 1;  // Grove A0, passive UART2 diagnostics only
constexpr uint32_t kLidarBaud = 115200;
constexpr uint8_t kLidarMotorPort = 0x08;  // M4, not a GPIO number

// OhStem Motor Driver V2 port bitmasks: M1, M2, M3, E1, E2.
constexpr uint8_t kWheelPorts[4] = {0x01, 0x02, 0x10, 0x20};
constexpr int8_t kWheelDirection[4] = {1, -1, -1, 1};
constexpr uint8_t kConveyorPort = 0x04;
// Flip to -1 only if bench testing confirms the installed conveyor wiring is
// reversed relative to PS4 R2 (pressed = forward).
constexpr int8_t kConveyorDirection = 1;

constexpr uint32_t kControlLoopFrequencyHz = 50;
constexpr float kTeleopMaxLinearMps = 0.35f;
constexpr float kTeleopMaxYawRadps = 1.20f;
constexpr int kTeleopDeadzonePercent = 12;
// PS4 right-stick negative X is mapped to canonical ROS +wz (CCW/left).
constexpr int8_t kTeleopTurnDirection = -1;

// Plausibility ceilings for sensor-fault rejection.  These are safety limits,
// not vehicle measurements and never unlock the drivetrain or odometry.
constexpr float kEncoderSafetyMaxWheelVelocityMps = 3.0f;
constexpr float kGyroSafetyMaxZRadps = 8.0f;

inline bool wiring_is_valid() {
    return kI2cSdaPin >= 0 && kI2cSclPin >= 0 &&
           kMotorDriverAddress == 0x54 && kPs4ReceiverAddress == 0x55;
}

// Metric odometry and live motor commands are intentionally coupled to the
// measured geometry. A nominal wheel size must never unlock vehicle motion.
inline bool hardware_map_is_valid() {
    return wiring_is_valid() && measurements_are_valid();
}

}  // namespace orc_profile
