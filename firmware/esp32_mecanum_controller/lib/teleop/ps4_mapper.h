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
//   leftX  < 0 = left,  leftX  > 0 = right
//   leftY  < 0 = rear,  leftY  > 0 = forward
//   rightX < 0 = left,  rightX > 0 = right
//
// This header deliberately has no Arduino dependency.  It is used by the
// firmware and by the native unit tests with exactly the same arithmetic.

enum class Ps4Direction : uint8_t {
    kStopped = 0,
    kForward,
    kForwardRight,
    kRight,
    kRearRight,
    kRear,
    kRearLeft,
    kLeft,
    kForwardLeft,
};

struct Ps4MapperConfig {
    float deadzone_percent = 12.0f;
    float max_linear_mps = 0.35f;
    float max_yaw_radps = 1.20f;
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
          max_yaw_radps_(std::fmax(0.0f, config.max_yaw_radps)) {}

    // Map the three requested PS4 axes to a body-frame velocity command.
    // Inputs outside the documented [-100, 100] range are safely clipped.
    TwistCmd map(int left_x, int left_y, int right_x) const {
        return map_with_details(left_x, left_y, right_x).twist;
    }

    // Same mapping with read-only information used by the periodic serial
    // status line.  The command returned here is identical to map(...).
    Ps4MapResult map_with_details(int left_x, int left_y, int right_x) const {
        Ps4MapResult result;
        result.direction = quantize_direction(left_x, left_y);
        result.translation_speed_mps = translation_speed(left_x, left_y);
        result.yaw_radps = yaw_speed(right_x);

        const float diagonal_component =
            result.translation_speed_mps * kInvSqrt2;
        switch (result.direction) {
            case Ps4Direction::kForward:
                result.twist.vx = result.translation_speed_mps;
                break;
            case Ps4Direction::kForwardRight:
                result.twist.vx = diagonal_component;
                result.twist.vy = -diagonal_component;
                break;
            case Ps4Direction::kRight:
                result.twist.vy = -result.translation_speed_mps;
                break;
            case Ps4Direction::kRearRight:
                result.twist.vx = -diagonal_component;
                result.twist.vy = -diagonal_component;
                break;
            case Ps4Direction::kRear:
                result.twist.vx = -result.translation_speed_mps;
                break;
            case Ps4Direction::kRearLeft:
                result.twist.vx = -diagonal_component;
                result.twist.vy = diagonal_component;
                break;
            case Ps4Direction::kLeft:
                result.twist.vy = result.translation_speed_mps;
                break;
            case Ps4Direction::kForwardLeft:
                result.twist.vx = diagonal_component;
                result.twist.vy = diagonal_component;
                break;
            case Ps4Direction::kStopped:
                break;
        }
        result.twist.wz = result.yaw_radps;
        return result;
    }

    // Quantize a non-zero left-stick vector into contiguous 45-degree sectors.
    // Angle zero is forward and positive angle rotates toward the right.  The
    // boundary convention is [center-22.5, center+22.5), so every input has
    // exactly one sector and the +22.5-degree boundary belongs to the next
    // clockwise sector.
    Ps4Direction quantize_direction(int left_x, int left_y) const {
        const float x = axis_unit(left_x);
        const float y = axis_unit(left_y);
        if (std::hypot(x, y) <= deadzone_) {
            return Ps4Direction::kStopped;
        }

        float angle_degrees = std::atan2(x, y) * 180.0f / kPi;
        if (angle_degrees < 0.0f) {
            angle_degrees += 360.0f;
        }

        int sector = static_cast<int>(std::floor(
            (angle_degrees + kSectorHalfWidthDegrees) / kSectorDegrees));
        sector %= 8;
        return static_cast<Ps4Direction>(sector + 1);
    }

    float translation_speed(int left_x, int left_y) const {
        const float magnitude = std::fmin(
            1.0f, std::hypot(axis_unit(left_x), axis_unit(left_y)));
        if (magnitude <= deadzone_) {
            return 0.0f;
        }
        const float remapped = (magnitude - deadzone_) / (1.0f - deadzone_);
        return max_linear_mps_ * clamp(remapped, 0.0f, 1.0f);
    }

    float yaw_speed(int right_x) const {
        return -axis_after_deadzone(right_x) * max_yaw_radps_;
    }

    static const char* direction_name(Ps4Direction direction) {
        switch (direction) {
            case Ps4Direction::kStopped: return "stop";
            case Ps4Direction::kForward: return "forward";
            case Ps4Direction::kForwardRight: return "forward-right";
            case Ps4Direction::kRight: return "right";
            case Ps4Direction::kRearRight: return "rear-right";
            case Ps4Direction::kRear: return "rear";
            case Ps4Direction::kRearLeft: return "rear-left";
            case Ps4Direction::kLeft: return "left";
            case Ps4Direction::kForwardLeft: return "forward-left";
        }
        return "unknown";
    }

private:
    static constexpr float kPi = 3.14159265358979323846f;
    static constexpr float kSectorDegrees = 45.0f;
    static constexpr float kSectorHalfWidthDegrees = 22.5f;
    static constexpr float kInvSqrt2 = 0.70710678118654752440f;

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
};
