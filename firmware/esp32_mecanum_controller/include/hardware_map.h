#pragma once

#include <cstdint>

#include "vehicle_measurements.h"

// Motor Driver V2 ports are logical bitmasks. M1/M2/E1/E2 use I2C;
// M3 uses local PWM; LiDAR uses an external TB6612 on the Grove D5/D6 port.

namespace orc_profile {

constexpr int kI2cSdaPin = 11;
constexpr int kI2cSclPin = 12;
constexpr uint32_t kI2cFrequencyHz = 100000;

constexpr uint8_t kMotorDriverAddress = 0x54;
constexpr uint8_t kPs4ReceiverAddress = 0x55;
constexpr uint8_t kMpu6050Address0 = 0x68;
constexpr uint8_t kMpu6050Address1 = 0x69;

// M3 remains the conveyor. These are ESP32 GPIO numbers, not D-pin labels.
constexpr int kM3In1Pin = 5;  // Yolo Uno D2
constexpr int kM3In2Pin = 4;  // Yolo Uno A3

// M4 follows the LiDAR motor: IN1 HIGH/IN2 LOW while LiDAR runs, both LOW otherwise.
constexpr int kM4In1Pin = 14;  // Yolo Uno A7
constexpr int kM4In2Pin = 13;  // Yolo Uno A6

// On this hub the D3/D4 port did not carry GPIO6 (yellow stayed at 0 V while
// GPIO6 was HIGH); a probe confirmed both D5/D6 wires are live GPIOs.
constexpr int kLidarRxPin = 9;  // Grove D5/D6 white (D6), UART1 RX; TX is not connected
constexpr int kLidarPwmPin = 8;  // Grove D5/D6 yellow (D5) -> external TB6612 PWMA
constexpr int kLidarDirPin = -1;  // AIN1/STBY tied to 3V3, AIN2 tied to GND
constexpr uint32_t kLidarBaud = 115200;
constexpr const char* kLidarMotorPort = "D5";

// OhStem Motor Driver V2 port bitmasks: M1, M2, M3, E1, E2.
constexpr uint8_t kWheelPorts[4] = {0x01, 0x02, 0x10, 0x20};
constexpr int8_t kWheelDirection[4] = {1, -1, -1, 1};
constexpr uint8_t kConveyorPort = 0x04;
// Flip to -1 only if bench testing confirms the installed conveyor wiring is
// reversed relative to PS4 R2 (pressed = forward).
constexpr int8_t kConveyorDirection = 1;

constexpr uint32_t kControlLoopFrequencyHz = 50;
// Hold yaw and re-learn the gyro bias (bounded +/-0.05 rad/s) while both rear
// encoders are still; see lib/odometry/odometry.h.
constexpr bool kStandstillGyroCorrection = true;
// 2S Li-ion/LiPo pack (8.4 V full). Below kBatteryLowV for 2 s: no Auto or
// return home. Below kBatteryCriticalV for 2 s: remote motion disarms; the PS4
// operator can still drive.
constexpr float kBatteryLowV = 7.2f;
constexpr float kBatteryCriticalV = 6.8f;

// Drive tuning, off until measured on the bench (docs/hardware/drive-tuning.md).
// Wheel order: front-left, front-right, rear-left, rear-right.
constexpr bool kMotorFeedforwardEnabled = false;
constexpr float kMotorFeedforwardGain[4] = {1.0f, 1.0f, 1.0f, 1.0f};
constexpr float kMotorFeedforwardDeadband[4] = {0.0f, 0.0f, 0.0f, 0.0f};
constexpr bool kYawRateLoopEnabled = false;
constexpr float kYawRateKp = 0.0f;
constexpr float kYawRateKi = 0.0f;
constexpr float kYawRateKd = 0.0f;
constexpr float kYawRateMaxCorrectionRadps = 0.3f;
// Open-loop wheel duty normalization reference, not a speed limit.
constexpr float kWheelDutyReferenceMps = 0.35f;
// Full speed (100 % duty at kWheelDutyReferenceMps); 0.10 m/s stalled the motors.
constexpr float kTeleopMaxLinearMps = 0.35f;
constexpr float kTeleopMaxYawRadps = 1.20f;
constexpr int kTeleopDeadzonePercent = 12;
// PS4 right-stick negative X is mapped to canonical ROS +wz (CCW/left).
constexpr int8_t kTeleopTurnDirection = -1;

constexpr float kRemoteMaxLinearMps = 0.35f;
constexpr float kRemoteMaxYawRadps = 1.20f;
constexpr float kRemoteMaxLinearAccelMps2 = 0.5f;
constexpr float kRemoteMaxYawAccelRadps2 = 1.5f;
constexpr uint16_t kRemoteLeaseStopMs = 200;
constexpr uint16_t kRemoteLeaseDisarmMs = 1000;

// Experimental encoder-assisted startup is disabled in normal firmware.
// Build the supervised first-trial image with
// `pio run -e s3_start_assist_trial` to opt in explicitly.
#if defined(ORC_ENCODER_START_ASSIST) && ORC_ENCODER_START_ASSIST
constexpr bool kEncoderStartAssistEnabled = true;
#else
constexpr bool kEncoderStartAssistEnabled = false;
#endif
constexpr float kEncoderStartAssistMinVxMps = 0.10f;
constexpr float kEncoderStartAssistMaxAbsVyMps = 0.01f;
constexpr float kEncoderStartAssistMaxAbsWzRadps = 0.05f;
constexpr float kEncoderStartAssistInitialDuty = 0.70f;
constexpr float kEncoderStartAssistDutyStep = 0.10f;
constexpr uint32_t kEncoderStartAssistStepUs = 2000000u;
constexpr uint32_t kEncoderStartAssistDeadlineUs = 8000000u;
constexpr uint32_t kEncoderStartAssistBaselineUs = 100000u;
constexpr uint32_t kEncoderStartAssistMaxSampleAgeUs = 100000u;
constexpr uint32_t kEncoderStartAssistHandbackUs = 250000u;
constexpr uint8_t kEncoderStartAssistMinForwardTicks = 2;
constexpr uint8_t kEncoderStartAssistMinForwardSamples = 2;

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
