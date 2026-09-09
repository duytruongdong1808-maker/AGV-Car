#pragma once

#include <cmath>
#include <cstdint>

// Bench-measured vehicle values only. Leave a value at 0 until it has been
// measured; hardware_map_is_valid() then keeps every drive motor disabled.
//
// These are deliberately separate from hardware_map.h's wiring constants and
// from nominal kit values.  A non-zero value here is an assertion that the
// corresponding bench procedure has actually been completed.

namespace orc_profile {

constexpr float kMeasuredWheelBaseXM = 0.0f;  // front-to-rear axle centres / 2 [m]
constexpr float kMeasuredWheelBaseYM = 0.0f;  // left-to-right axle centres / 2 [m]
constexpr float kMeasuredEffectiveWheelRadiusM = 0.0f;  // roll test result [m]
constexpr float kMeasuredEncoderTicksPerWheelRev = 0.0f;  // E1 10-turn test / 10

// Encoder direction is measured by comparing raw ticks while a wheel is
// driven in the canonical positive wheel direction.  Zero means unknown.
constexpr int8_t kMeasuredE1EncoderPolarity = 0;  // E1 rear-left: -1 or +1
constexpr int8_t kMeasuredE2EncoderPolarity = 0;  // E2 rear-right: -1 or +1

// MPU6050 gyro z is measured while the chassis is turned in a known CCW
// direction.  Bias is stored in sensor-frame rad/s after the diagnostic
// workflow's dps-to-rad/s conversion.  A real zero bias is valid only when the
// explicit validity flag is set true.
constexpr int8_t kMeasuredGyroZPolarity = 0;       // -1 or +1
constexpr float kMeasuredGyroZBiasRadps = 0.0f;     // stationary bias [rad/s]
constexpr bool kMeasuredGyroZBiasValid = false;

inline bool measurements_are_valid() {
    // Drive safety requires measured metric geometry and encoder scale.  It
    // intentionally does not use any nominal value from hardware_map.h.
    return std::isfinite(kMeasuredWheelBaseXM) && kMeasuredWheelBaseXM > 0.0f &&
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
