#pragma once

// Bench-measured vehicle values only. Leave a value at 0 until it has been
// measured; hardware_map_is_valid() then keeps every drive motor disabled.

namespace orc_profile {

constexpr float kMeasuredWheelBaseXM = 0.0f;  // front-to-rear axle centres / 2 [m]
constexpr float kMeasuredEffectiveWheelRadiusM = 0.0f;  // roll test result [m]
constexpr float kMeasuredEncoderTicksPerWheelRev = 0.0f;  // E1 10-turn test / 10

inline bool measurements_are_valid() {
    return kMeasuredWheelBaseXM > 0.0f &&
           kMeasuredEffectiveWheelRadiusM > 0.0f &&
           kMeasuredEncoderTicksPerWheelRev > 0.0f;
}

}  // namespace orc_profile
