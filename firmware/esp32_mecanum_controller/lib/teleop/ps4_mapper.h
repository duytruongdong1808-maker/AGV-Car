// Copyright 2026 Truong Dong Duy
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include <cmath>
#include <cstdint>

#include "mecanum/mecanum.h"

// ============================================================================
// PS4 teleoperation mapping
// ============================================================================
//
// The OhStem Gamepad library presents sticks as integer percentages:
//   leftX  < 0 = turn left,  leftX  > 0 = turn right
//   leftY  < 0 = reverse,    leftY  > 0 = forward
//
// This vehicle intentionally uses arcade steering: it never commands lateral
// mecanum motion or diagonal motion. Left/right has priority and commands an
// in-place turn; only a centred leftX permits straight forward/reverse motion.
// rightX is retained in the interface for receiver compatibility but ignored.
//
// This header deliberately has no Arduino dependency.  It is used by the
// firmware and by the native unit tests with exactly the same arithmetic.

enum class Ps4Direction : uint8_t {
    kStopped = 0,
    kForward,
    kRear,
    kTurnLeft,
    kTurnRight,
};

struct Ps4MapperConfig {
    float deadzone_percent = 12.0f;
    float max_linear_mps = 0.35f;
    float max_yaw_radps = 1.20f;
    // Convert the PS4 left-stick axis to canonical ROS yaw: left/CCW is +wz.
    // The stick reports left as a negative X value, so the canonical default
    // is -1. Hardware-specific actuator inversion belongs in ControlLoop.
    int8_t turn_direction = -1;
};

struct Ps4MapResult {
    TwistCmd twist{0.0f, 0.0f, 0.0f};
    Ps4Direction direction = Ps4Direction::kStopped;
    float translation_speed_mps = 0.0f;
    float yaw_radps = 0.0f;
};

class Ps4Mapper {
public:
    explicit Ps4Mapper(const Ps4MapperConfig& config = Ps4MapperConfig())
        : deadzone_(clamp(config.deadzone_percent, 0.0f, 99.0f) / 100.0f),
          max_linear_mps_(std::fmax(0.0f, config.max_linear_mps)),
          max_yaw_radps_(std::fmax(0.0f, config.max_yaw_radps)),
          turn_direction_(config.turn_direction < 0 ? -1.0f : 1.0f) {}

    // Map the PS4 axes to straight-only arcade steering. right_x is ignored so
    // the left stick is the sole, unambiguous motion control. The returned
    // twist uses ROS REP-103 yaw signs (left/CCW = positive wz).
    TwistCmd map(int left_x, int left_y, int right_x) const {
        return map_with_details(left_x, left_y, right_x).twist;
    }

    // Map rightY directly to signed conveyor speed. The PS4 receiver reports
    // up as positive, and the same configured deadzone is used for teleop.
    int map_conveyor_percent(int right_y) const {
        return static_cast<int>(std::lround(
            axis_after_deadzone(right_y) * 100.0f));
    }

    // Same mapping with read-only information used by the periodic serial
    // status line.  The command returned here is identical to map(...).
    Ps4MapResult map_with_details(int left_x, int left_y, int right_x) const {
        (void)right_x;
        Ps4MapResult result;
        const float turn = axis_after_deadzone(left_x);
        if (turn < 0.0f) {
            result.direction = Ps4Direction::kTurnLeft;
            result.yaw_radps = turn_direction_ * turn * max_yaw_radps_;
            result.twist.wz = result.yaw_radps;
            return result;
        }
        if (turn > 0.0f) {
            result.direction = Ps4Direction::kTurnRight;
            result.yaw_radps = turn_direction_ * turn * max_yaw_radps_;
            result.twist.wz = result.yaw_radps;
            return result;
        }

        const float linear = axis_after_deadzone(left_y);
        result.twist.vx = linear * max_linear_mps_;
        result.translation_speed_mps = std::fabs(result.twist.vx);
        result.direction = linear > 0.0f ? Ps4Direction::kForward
                                         : linear < 0.0f ? Ps4Direction::kRear
                                                        : Ps4Direction::kStopped;
        return result;
    }

    static const char* direction_name(Ps4Direction direction) {
        switch (direction) {
            case Ps4Direction::kStopped: return "stop";
            case Ps4Direction::kForward: return "forward";
            case Ps4Direction::kRear: return "rear";
            case Ps4Direction::kTurnLeft: return "turn-left";
            case Ps4Direction::kTurnRight: return "turn-right";
        }
        return "unknown";
    }

private:
    static float clamp(float value, float lower, float upper) {
        return std::fmax(lower, std::fmin(upper, value));
    }

    static float axis_unit(int value) {
        return clamp(static_cast<float>(value), -100.0f, 100.0f) / 100.0f;
    }

    float axis_after_deadzone(int value) const {
        const float axis = axis_unit(value);
        const float magnitude = std::fabs(axis);
        if (magnitude <= deadzone_) {
            return 0.0f;
        }
        const float remapped =
            clamp((magnitude - deadzone_) / (1.0f - deadzone_), 0.0f, 1.0f);
        return axis < 0.0f ? -remapped : remapped;
    }

    float deadzone_;
    float max_linear_mps_;
    float max_yaw_radps_;
    float turn_direction_;
};
