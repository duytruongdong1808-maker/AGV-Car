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

#include <cstdint>

#include "hardware_map.h"
#include "mecanum/mecanum.h"

// A short, fail-closed command lease for the dashboard's hand-gesture input.
// Only a finger count is accepted, so browser input cannot select a speed.
class GestureLease {
public:
    static constexpr uint32_t kTimeoutUs = 500000;
    static constexpr float kMaxLinearMps =
        0.5f * orc_profile::kTeleopMaxLinearMps;

    enum class ControlMode : uint8_t {
        kPs4 = 0,
        kCamera,
    };

    enum class ArmResult : uint8_t {
        kArmed = 0,
        kCalibrationLocked,
        kMotorDriverUnavailable,
        kHeartbeatUnavailable,
        kPs4Priority,
        kCameraModeRequired,
    };

    bool select_mode(ControlMode mode, bool ps4_connected) {
        if (mode == ControlMode::kCamera && ps4_connected) {
            stop();
            mode_ = ControlMode::kPs4;
            return false;
        }
        mode_ = mode;
        stop();
        return true;
    }

    ArmResult arm(uint32_t now_us, bool drive_calibration_ready,
                  bool motor_driver_ready, bool heartbeat_alive,
                  bool ps4_connected) {
        if (!drive_calibration_ready) {
            stop();
            return ArmResult::kCalibrationLocked;
        }
        if (!motor_driver_ready) {
            stop();
            return ArmResult::kMotorDriverUnavailable;
        }
        if (!heartbeat_alive) {
            stop();
            return ArmResult::kHeartbeatUnavailable;
        }
        if (ps4_connected) {
            stop();
            mode_ = ControlMode::kPs4;
            return ArmResult::kPs4Priority;
        }
        if (mode_ != ControlMode::kCamera) {
            stop();
            return ArmResult::kCameraModeRequired;
        }

        armed_ = true;
        command_ = {};
        finger_count_ = 0;
        last_command_us_ = now_us;
        return ArmResult::kArmed;
    }

    // Exactly one finger goes forward, exactly two goes backward. Zero,
    // multiple hands, and every other count are represented as a zero command.
    bool set_finger_count(int finger_count, uint32_t now_us,
                          bool ps4_connected) {
        if (ps4_connected) {
            stop();
            mode_ = ControlMode::kPs4;
            return false;
        }
        if (!armed_ || mode_ != ControlMode::kCamera) return false;

        finger_count_ = finger_count == 1 || finger_count == 2
                            ? static_cast<uint8_t>(finger_count)
                            : 0;
        command_ = {};
        if (finger_count_ == 1) command_.vx = kMaxLinearMps;
        if (finger_count_ == 2) command_.vx = -kMaxLinearMps;
        last_command_us_ = now_us;
        return true;
    }

    // Must be called by the 50 Hz control loop. A PS4 packet takes priority,
    // and a missed wireless heartbeat disarms the camera source.
    bool update(uint32_t now_us, bool ps4_connected) {
        if (ps4_connected) {
            mode_ = ControlMode::kPs4;
            stop();
        } else if (armed_ && now_us - last_command_us_ >= kTimeoutUs) {
            stop();
        }
        return armed_;
    }

    void stop() {
        armed_ = false;
        command_ = {};
        finger_count_ = 0;
    }

    bool armed() const { return armed_; }
    uint32_t last_command_us() const { return last_command_us_; }
    ControlMode mode() const { return mode_; }
    uint8_t finger_count() const { return finger_count_; }
    const TwistCmd& command() const { return command_; }

private:
    TwistCmd command_{0.0f, 0.0f, 0.0f};
    uint32_t last_command_us_ = 0;
    uint8_t finger_count_ = 0;
    bool armed_ = false;
    ControlMode mode_ = ControlMode::kPs4;
};
