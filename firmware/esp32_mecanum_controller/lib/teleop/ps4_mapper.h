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
// Stick axes are percentages. leftY commands vx, leftX commands vy, and
// rightX commands yaw. Translation is scaled as a vector to preserve the
// configured speed limit during diagonal motion.
//
// This header deliberately has no Arduino dependency.  It is used by the
// firmware and by the native unit tests with exactly the same arithmetic.

enum class Ps4Direction : uint8_t {
    kStopped = 0,
    kForward,
    kRear,
    kTurnLeft,
    kTurnRight,
    kStrafeLeft,
    kStrafeRight,
    kForwardLeft,
    kForwardRight,
    kRearLeft,
    kRearRight,
    kMixed,
};

struct Ps4MapperConfig {
    float deadzone_percent = 12.0f;
    float max_linear_mps = 0.35f;
    float max_yaw_radps = 1.20f;
    // Convert the PS4 right-stick axis to canonical ROS yaw: left/CCW is +wz.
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

    // The returned twist uses ROS REP-103 signs (left/CCW = positive wz).
    TwistCmd map(int left_x, int left_y, int right_x) const {
        return map_with_details(left_x, left_y, right_x).twist;
    }

    // Triggers are raw 0..1023 values. L2 reverses, R2 feeds forward; pressing
    // both beyond the deadzone is an explicit stop.
    int map_conveyor_percent(int left_trigger, int right_trigger) const {
        const float left = trigger_after_deadzone(left_trigger);
        const float right = trigger_after_deadzone(right_trigger);
        if (left > 0.0f && right > 0.0f) return 0;
        return static_cast<int>(std::lround((right - left) * 100.0f));
    }

    // Same mapping with read-only information used by the periodic serial
    // status line.  The command returned here is identical to map(...).
    Ps4MapResult map_with_details(int left_x, int left_y, int right_x) const {
        Ps4MapResult result;
        float vx = axis_after_deadzone(left_y);
        // The receiver reports leftX > 0 with the stick pushed left, i.e. +vy.
        float vy = axis_after_deadzone(left_x);
        const float magnitude = std::hypot(vx, vy);
        if (magnitude > 1.0f) {
            vx /= magnitude;
            vy /= magnitude;
        }
        result.twist.vx = vx * max_linear_mps_;
        result.twist.vy = vy * max_linear_mps_;
        result.translation_speed_mps = std::hypot(result.twist.vx, result.twist.vy);
        const float turn = axis_after_deadzone(right_x);
        result.yaw_radps = turn_direction_ * turn * max_yaw_radps_;
        result.twist.wz = result.yaw_radps;
        const bool moving = result.translation_speed_mps > 0.0f;
        const bool turning = result.twist.wz != 0.0f;
        if (moving && turning) {
            result.direction = Ps4Direction::kMixed;
        } else if (turning) {
            result.direction = result.twist.wz > 0.0f
                                   ? Ps4Direction::kTurnLeft
                                   : Ps4Direction::kTurnRight;
        } else if (!moving) {
            result.direction = Ps4Direction::kStopped;
        } else if (result.twist.vx > 0 && result.twist.vy > 0) {
            result.direction = Ps4Direction::kForwardLeft;
        } else if (result.twist.vx > 0 && result.twist.vy < 0) {
            result.direction = Ps4Direction::kForwardRight;
        } else if (result.twist.vx < 0 && result.twist.vy > 0) {
            result.direction = Ps4Direction::kRearLeft;
        } else if (result.twist.vx < 0 && result.twist.vy < 0) {
            result.direction = Ps4Direction::kRearRight;
        } else if (result.twist.vx > 0) {
            result.direction = Ps4Direction::kForward;
        } else if (result.twist.vx < 0) {
            result.direction = Ps4Direction::kRear;
        } else if (result.twist.vy > 0) {
            result.direction = Ps4Direction::kStrafeLeft;
        } else {
            result.direction = Ps4Direction::kStrafeRight;
        }
        return result;
    }

    static const char* direction_name(Ps4Direction direction) {
        switch (direction) {
            case Ps4Direction::kStopped: return "stop";
            case Ps4Direction::kForward: return "forward";
            case Ps4Direction::kRear: return "rear";
            case Ps4Direction::kTurnLeft: return "turn-left";
            case Ps4Direction::kTurnRight: return "turn-right";
            case Ps4Direction::kStrafeLeft: return "strafe-left";
            case Ps4Direction::kStrafeRight: return "strafe-right";
            case Ps4Direction::kForwardLeft: return "forward-left";
            case Ps4Direction::kForwardRight: return "forward-right";
            case Ps4Direction::kRearLeft: return "rear-left";
            case Ps4Direction::kRearRight: return "rear-right";
            case Ps4Direction::kMixed: return "mixed";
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

    float trigger_after_deadzone(int value) const {
        const float trigger =
            clamp(static_cast<float>(value), 0.0f, 1023.0f) / 1023.0f;
        if (trigger <= deadzone_) return 0.0f;
        return clamp((trigger - deadzone_) / (1.0f - deadzone_), 0.0f, 1.0f);
    }

    float deadzone_;
    float max_linear_mps_;
    float max_yaw_radps_;
    float turn_direction_;
};
