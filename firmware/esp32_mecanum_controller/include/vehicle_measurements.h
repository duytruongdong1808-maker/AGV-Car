#pragma once

#include <cmath>
#include <cstdint>

#include "robot_config.h"

// Bench-measured vehicle values only. Leave a value at 0 until it has been
// measured; hardware_map_is_valid() then keeps every drive motor disabled.
//
// Geometry comes only from config/robot/robot_params_real.yaml, generated as
// robot_config.h at every PlatformIO build. It remains a sentinel until the
// corresponding bench procedure has actually been completed. The remaining
// encoder and IMU values below are firmware-specific calibration records.

namespace orc_profile {

// External TB6612 VM uses a separate regulated 5 V supply. Zero means no
// verified calibration for this new motor/supply combination.
// With zero calibration, positive output requires the explicit bench override
// below; the 100% bench ceiling is not proof of motor-voltage compatibility.
// Set a measured value only after validating this hardware. No serial override.
constexpr float kMeasuredLidarMaxDuty = 0.0f;
// Explicit operator-requested bring-up override, not a measured calibration.
// It permits PID bring-up with the existing bench duty ceiling below.
constexpr bool kLidarMotorBenchOverride = true;
// Start at the explicit 100% bench ceiling, then follow the selected LDS02RR
// speed target once packets report rotation.
constexpr bool kLidarFixedFullDuty = false;
// Operator-selected running duty after the 100% startup: the first positive
// speed packet switches from the PID output to this fixed duty. 0 = PID.
constexpr float kLidarFixedRunningDuty = 0.8f;

constexpr float kMeasuredWheelBaseXM = orc_robot_config::wheel_base_x;
constexpr float kMeasuredWheelBaseYM = orc_robot_config::wheel_base_y;
constexpr float kMeasuredEffectiveWheelRadiusM = orc_robot_config::wheel_radius;
// Hand measurements: the initial five-turn runs gave E1=1504.4 and E2=1491.6;
// the 2026-09-18 marked ten-turn confirmation gave E1=1494.6 and E2=1498.2
// ticks/wheel-revolution. Keep the rounded common scale until a ground-roll
// distance calibration can separate encoder scale from effective wheel radius.
constexpr float kMeasuredEncoderTicksPerWheelRev = 1498.0f;

// Encoder direction is measured by comparing raw ticks while a wheel is
// driven in the canonical positive wheel direction.  Zero means unknown.
constexpr int8_t kMeasuredE1EncoderPolarity = -1; // E1 rear-left: forward decreased raw ticks
constexpr int8_t kMeasuredE2EncoderPolarity = 1;  // E2 rear-right: -1 or +1

// MPU6050 gyro z is measured while the chassis is turned in a known CCW
// direction.  Bias is stored in sensor-frame rad/s after the diagnostic
// workflow's dps-to-rad/s conversion.  A real zero bias is valid only when the
// explicit validity flag is set true.
// A manual CCW chassis rotation produced a negative sensor-frame rate, hence
// polarity -1. Bias is the mean of 100 stationary samples from GYRO_BIAS.
constexpr int8_t kMeasuredGyroZPolarity = -1;
constexpr float kMeasuredGyroZBiasRadps = -0.01160711f;
constexpr bool kMeasuredGyroZBiasValid = true;

inline bool measurements_are_valid() {
    // Drive safety requires generated measured geometry and encoder scale.
    return orc_robot_config::robot_config_is_valid() &&
           std::isfinite(kMeasuredWheelBaseXM) && kMeasuredWheelBaseXM > 0.0f &&
           std::isfinite(kMeasuredWheelBaseYM) && kMeasuredWheelBaseYM > 0.0f &&
           std::isfinite(kMeasuredEffectiveWheelRadiusM) &&
           kMeasuredEffectiveWheelRadiusM > 0.0f &&
           std::isfinite(kMeasuredEncoderTicksPerWheelRev) &&
           kMeasuredEncoderTicksPerWheelRev > 0.0f;
}

inline bool odometry_measurements_are_valid() {
    return measurements_are_valid() &&
           (kMeasuredE1EncoderPolarity == -1 || kMeasuredE1EncoderPolarity == 1) &&
           (kMeasuredE2EncoderPolarity == -1 || kMeasuredE2EncoderPolarity == 1) &&
           (kMeasuredGyroZPolarity == -1 || kMeasuredGyroZPolarity == 1) &&
           kMeasuredGyroZBiasValid && std::isfinite(kMeasuredGyroZBiasRadps);
}

}  // namespace orc_profile
