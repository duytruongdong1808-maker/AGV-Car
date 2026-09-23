#pragma once

#include <algorithm>
#include <cmath>

#include "openbot_config.h"

namespace openbot_drive {

struct WheelCommand {
    int front_left = 0;
    int front_right = 0;
    int rear_left = 0;
    int rear_right = 0;
};

inline float axis_after_deadzone(float input, float deadzone) {
    const float axis = std::max(-1.0f, std::min(input, 1.0f));
    const float magnitude = std::fabs(axis);
    if (magnitude <= deadzone) return 0.0f;
    const float remapped = (magnitude - deadzone) / (1.0f - deadzone);
    return axis < 0.0f ? -remapped : remapped;
}

// Canonical wheel signs mirror the current ORC mecanum inverse kinematics:
// straight=(+,+,+,+), turn left=(-,+,-,+), turn right=(+,-,+,-).
inline WheelCommand straight_or_spin(float forward, float turn,
                                    float deadzone) {
    const float yaw = axis_after_deadzone(turn, deadzone);
    if (yaw != 0.0f) {
        const int percent = static_cast<int>(std::lround(
            yaw * openbot_config::kMotorFullScalePercent));
        return {-percent, percent, -percent, percent};
    }
    const int percent = static_cast<int>(std::lround(
        axis_after_deadzone(forward, deadzone) *
        openbot_config::kMotorFullScalePercent));
    return {percent, percent, percent, percent};
}

inline WheelCommand from_receiver(int left_x, int left_y) {
    // The receiver reports left as negative X. Turn always takes precedence
    // over forward/reverse, matching Ps4Mapper in the primary firmware.
    return straight_or_spin(static_cast<float>(left_y) / 100.0f,
                            -static_cast<float>(left_x) / 100.0f,
                            static_cast<float>(
                                openbot_config::kReceiverTurnDeadzonePercent) /
                                100.0f);
}

inline WheelCommand from_openbot(int left, int right) {
    left = std::max(-openbot_config::kOpenBotFullScale,
                    std::min(left, openbot_config::kOpenBotFullScale));
    right = std::max(-openbot_config::kOpenBotFullScale,
                     std::min(right, openbot_config::kOpenBotFullScale));
    const float scale = 2.0f * openbot_config::kOpenBotFullScale;
    const float forward = static_cast<float>(left + right) / scale;
    const float turn = static_cast<float>(right - left) /
                       openbot_config::kOpenBotFullScale;
    return straight_or_spin(
        forward, turn,
        static_cast<float>(openbot_config::kPhoneTurnDeadzonePercent) /
            100.0f);
}

}  // namespace openbot_drive
