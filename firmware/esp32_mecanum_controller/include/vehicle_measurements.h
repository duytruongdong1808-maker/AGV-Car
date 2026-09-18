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

constexpr float kMeasuredWheelBaseXM = orc_robot_config::wheel_base_x;
constexpr float kMeasuredWheelBaseYM = orc_robot_config::wheel_base_y;
constexpr float kMeasuredEffectiveWheelRadiusM = orc_robot_config::wheel_radius;
// Initial average from two five-turn hand measurements: E1=1504.4 and
// E2=1491.6 ticks/wheel-revolution. Refine with a longer ground-roll test.
constexpr float kMeasuredEncoderTicksPerWheelRev = 1498.0f;

// Encoder direction is measured by comparing raw ticks while a wheel is
// driven in the canonical positive wheel direction.  Zero means unknown.
constexpr int8_t kMeasuredE1EncoderPolarity = 1;  // E1 rear-left: -1 or +1
constexpr int8_t kMeasuredE2EncoderPolarity = 1;  // E2 rear-right: -1 or +1

// MPU6050 gyro z is measured while the chassis is turned in a known CCW
// direction.  Bias is stored in sensor-frame rad/s after the diagnostic
// workflow's dps-to-rad/s conversion.  A real zero bias is valid only when the
// explicit validity flag is set true.
constexpr int8_t kMeasuredGyroZPolarity = 0;       // -1 or +1
constexpr float kMeasuredGyroZBiasRadps = 0.0f;     // stationary bias [rad/s]
constexpr bool kMeasuredGyroZBiasValid = false;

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
