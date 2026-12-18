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

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

#include "drivers/interfaces.h"
#include "mecanum/mecanum.h"
#include "pid/pid.h"

// ============================================================================
// Command arbitration and failsafe, as a pure state machine
// ============================================================================
//
// This is the safety-critical half of the firmware, deliberately kept free of
// Arduino.h and any hardware header so it can be exercised on a
// laptop.  Everything it needs from the outside world arrives as arguments:
// motors through IMotors, and time as an explicit microsecond stamp.
//
// Time is injected rather than read from millis() for one reason: a failsafe
// that can only be tested by sleeping in real time is a failsafe nobody tests.
// With an injected clock the 0.5 s lease expiry is an ordinary unit test that
// runs in microseconds.
//
// Three independent conditions stop the wheels.  They are separate because
// they fail separately, and collapsing them would hide which one fired:
//
//   1. Command lease expiry — no fresh teleop command within
//      COMMAND_TIMEOUT_US. This is the normal case when the PS4 input stream
//      goes quiet without the receiver noticing yet.
//   2. Command-link disconnect — the local PS4 input or hardware heartbeat is
//      no longer live. A robot that keeps rolling after losing its command
//      source is the single most dangerous state this firmware can be in, so
//      this stops immediately rather than waiting for the lease to run out.
//   3. Unmeasured hardware constants — hardware_map.h still holds sentinels.
//      Commanding motors with invented geometry is worse than not moving.
//
// The loop rate is enforced by the caller passing monotonically increasing
// timestamps; update() itself never blocks and never sleeps.

enum class StopReason : uint8_t {
    kNone = 0,          // wheels are being driven from a live command
    kNeverCommanded,    // nothing has arrived since boot
    kCommandTimeout,    // the 0.5 s lease expired
    kAgentDisconnected, // local command source or heartbeat lost
    kHardwareNotMeasured, // hardware_map.h still contains sentinel values
    kDiagnosticMode,    // outputs are intentionally disabled in diagnostics
    kMotorIoFailure,    // a wheel command or stop was not accepted by hardware
    kControlDeadlineMissed,
    kInvalidCommand,    // command or derived wheel outputs are not finite
    kWheelStall,
    kEncoderFeedbackLost,
    kInvalidWheelControlConfig,
};

// Open-loop duty correction per wheel, from a bench duty->speed sweep:
// duty_out = sign(d) * (deadband + (1 - deadband) * gain * |d|). Disabled
// (identity) until measured; see docs/hardware/drive-tuning.md.
struct MotorFeedforward {
    bool enabled = false;
    float gain[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    float deadband[4] = {0.0f, 0.0f, 0.0f, 0.0f};

    float apply(int wheel, float duty) const {
        if (!enabled || std::fabs(duty) < 1e-4f) return duty;
        const float magnitude = deadband[wheel] +
            (1.0f - deadband[wheel]) * gain[wheel] * std::fabs(duty);
        return std::copysign(std::fmin(magnitude, 1.0f), duty);
    }
};

// Body yaw-rate loop on the gyro: only two wheels have encoders, so the body
// rate, not each wheel, is closed. The correction is added to the commanded
// wz before kinematics. Disabled until tuned on the bench.
struct YawRateLoopConfig {
    bool enabled = false;
    float kp = 0.0f;
    float ki = 0.0f;
    float kd = 0.0f;
    float max_correction_radps = 0.3f;
};

// Experimental rear-wheel speed loop. Keep disabled until wheel feedback has
// been validated on the bench. Gains are duty per m/s (D defaults to zero).
struct WheelVelocityLoopConfig {
    bool enabled = false;
    float kp = 0.0f;
    float ki = 0.0f;
    float kd = 0.0f;
    float max_correction_duty = 0.35f;
    float max_duty_slew_per_second = 0.5f;  // Existing rear nonzero duty fall rate.
    std::array<float, 4> max_duty_rise_per_second{{0.5f, 0.5f, 0.5f, 0.5f}};
    uint32_t stall_timeout_us = 750000;
    float minimum_setpoint_mps = 0.01f;
    float motion_threshold_mps = 0.005f;
    float startup_duty_cap = 0.35f;
    float startup_duty_ramp_per_second = 0.5f;
};

class ControlLoop {
public:
    // 0.5 s matches the twist_mux input timeout on the ROS side, so a source
    // that goes quiet is dropped at the same moment by both ends of the link.
    static constexpr uint32_t kCommandTimeoutUs = 500000;

    // Wheel command magnitude the drivetrain is allowed to reach, in the same
    // units inverse_kinematics() produces.  Desaturation happens before
    // anything is written to the motors so a large combined twist cannot
    // alias into a different translation/rotation mix.
    ControlLoop(IMotors& motors,
                const MecanumKinematics& kinematics,
                float max_wheel_velocity,
                bool hardware_measured)
        : motors_(motors),
          kinematics_(kinematics),
          max_wheel_velocity_(max_wheel_velocity),
          hardware_measured_(hardware_measured) {}

    // Record a local PS4 teleop command (or a test command) and its arrival
    // time. Does not touch the motors: only update() drives hardware, so there
    // is exactly one place where the failsafe can be bypassed.
    void on_command(const TwistCmd& twist, uint32_t now_us, uint8_t source = 0,
                    bool explicit_zero = true) {
        const bool stopped = twist.vx == 0.0f && twist.vy == 0.0f && twist.wz == 0.0f;
        if (source != command_source_) {
            reset_wheel_velocity_state();
            command_source_ = source;
        }
        if (stopped && explicit_zero) {
            reset_wheel_velocity_state();
            wheel_fault_latched_ = false;
        }
        command_ = twist;
        last_command_us_ = now_us;
        has_command_ = true;
    }

    void set_agent_connected(bool connected) {
        agent_connected_ = connected;
    }

    void reset_wheel_velocity_controller() { reset_wheel_velocity_state(); }

    void set_feedforward(const MotorFeedforward& feedforward) { feedforward_ = feedforward; }

    void set_wheel_velocity_loop(const WheelVelocityLoopConfig& config) {
        wheel_config_ = config;
        wheel_left_pid_ = PidController(config.kp, config.ki, config.kd,
            config.max_correction_duty, config.max_correction_duty);
        wheel_right_pid_ = PidController(config.kp, config.ki, config.kd,
            config.max_correction_duty, config.max_correction_duty);
        reset_wheel_velocity_state();
    }

    void set_measured_rear_wheel_speeds(float left_mps, float right_mps, bool valid) {
        measured_rear_left_mps_ = left_mps;
        measured_rear_right_mps_ = right_mps;
        measured_wheels_valid_ = valid && std::isfinite(left_mps) &&
                                 std::isfinite(right_mps);
    }

    void set_yaw_rate_loop(const YawRateLoopConfig& config) {
        yaw_config_ = config;
        yaw_pid_ = PidController(config.kp, config.ki, config.kd,
                                 config.max_correction_radps, config.max_correction_radps);
    }

    // Latest gyro yaw rate [rad/s, CCW]; invalid samples pause the loop.
    void set_measured_yaw_rate(float wz, bool valid) {
        measured_wz_ = wz;
        measured_wz_valid_ = valid && std::isfinite(wz);
    }

    // Drive one control cycle.  Safe to call at any rate; the caller decides
    // the period.  Returns the reason the wheels are stopped, or kNone when a
    // live command is being followed.
    StopReason update(uint32_t now_us) {
        stop_attempted_ = false;
        const StopReason reason = evaluate(now_us);
        if (reason != StopReason::kNone) {
            const StopReason stop_result = stop_all(reason);
            last_stop_reason_ = stop_result;
            return stop_result;
        }

        if (wheel_config_.enabled && wheel_fault_latched_) {
            const StopReason stopped = stop_all(wheel_fault_reason_);
            last_stop_reason_ = stopped;
            return stopped;
        }

        const WheelVelocities raw_wheels =
            kinematics_.inverse_kinematics(yaw_corrected(command_, now_us));
        if (!wheel_velocities_are_finite(raw_wheels)) {
            last_stop_reason_ = stop_all(StopReason::kInvalidCommand);
            return last_stop_reason_;
        }

        const WheelVelocities wheels =
            desaturate_wheel_velocities(raw_wheels, max_wheel_velocity_);
        float duties[4] = {
            feedforward_.apply(0, wheels.v0 / max_wheel_velocity_),
            feedforward_.apply(1, wheels.v1 / max_wheel_velocity_),
            feedforward_.apply(2, wheels.v2 / max_wheel_velocity_),
            feedforward_.apply(3, wheels.v3 / max_wheel_velocity_),
        };
        if (wheel_config_.enabled) {
            if (!measured_wheels_valid_) {
                return latch_wheel_fault(StopReason::kEncoderFeedbackLost);
            }
            const float setpoints[2] = {wheels.v2, wheels.v3};
            const float measured[2] = {measured_rear_left_mps_, measured_rear_right_mps_};
            PidController* controllers[2] = {&wheel_left_pid_, &wheel_right_pid_};
            for (int rear = 0; rear < 2; ++rear) {
                const int wheel = rear + 2;
                if (setpoints[rear] == 0.0f) {
                    controllers[rear]->reset();
                    duties[wheel] = 0.0f;
                    previous_rear_duty_[rear] = 0.0f;
                    // A wheel intentionally held at zero is no longer stalling.
                    stall_timing_[rear] = false;
                    stall_started_us_[rear] = 0;
                    previous_setpoint_[rear] = 0.0f;
                    continue;
                }
                if (std::signbit(setpoints[rear]) != std::signbit(previous_setpoint_[rear])) {
                    controllers[rear]->reset();
                    previous_rear_duty_[rear] = 0.0f;
                    stall_timing_[rear] = false;
                }
                previous_setpoint_[rear] = setpoints[rear];
                if (std::fabs(measured[rear]) < wheel_config_.motion_threshold_mps ||
                    std::signbit(measured[rear]) != std::signbit(setpoints[rear])) {
                    if (!stall_timing_[rear]) {
                        stall_timing_[rear] = true;
                        stall_started_us_[rear] = now_us;
                    } else if (now_us - stall_started_us_[rear] >= wheel_config_.stall_timeout_us) {
                        return latch_wheel_fault(StopReason::kWheelStall);
                    }
                } else {
                    stall_timing_[rear] = false;
                }
                const float dt = speed_update_ready_
                    ? static_cast<float>(now_us - last_speed_update_us_) * 1e-6f
                    : 1.0f / 50.0f;
                if (dt <= 0.0f || dt > 0.1f) {
                    controllers[rear]->reset();
                    return latch_wheel_fault(StopReason::kEncoderFeedbackLost);
                }
                const float correction = controllers[rear]->compute(
                    setpoints[rear], measured[rear], dt);
                float request = duties[wheel] + correction;
                const bool below_start_threshold =
                    std::fabs(measured[rear]) < wheel_config_.motion_threshold_mps ||
                    std::signbit(measured[rear]) != std::signbit(setpoints[rear]);
                if (below_start_threshold) {
                    const float startup_ramp = std::min(
                        wheel_config_.startup_duty_cap,
                        wheel_config_.startup_duty_ramp_per_second *
                            static_cast<float>(now_us - stall_started_us_[rear]) * 1e-6f);
                    const float startup_request = std::min(
                        std::max(std::fabs(request), startup_ramp),
                        wheel_config_.startup_duty_cap);
                    request = std::copysign(startup_request, setpoints[rear]);
                }
                const float target = std::clamp(request,
                    std::signbit(setpoints[rear]) ? -1.0f : 0.0f,
                    std::signbit(setpoints[rear]) ? 0.0f : 1.0f);
                const bool rising = std::fabs(target) > std::fabs(previous_rear_duty_[rear]);
                const float max_step = dt * (rising ? wheel_config_.max_duty_rise_per_second[wheel]
                                                    : wheel_config_.max_duty_slew_per_second);
                duties[wheel] = std::clamp(target,
                    previous_rear_duty_[rear] - max_step,
                    previous_rear_duty_[rear] + max_step);
                if (below_start_threshold) {
                    duties[wheel] = std::copysign(
                        std::min(std::fabs(duties[wheel]),
                                 wheel_config_.startup_duty_cap),
                        setpoints[rear]);
                }
                previous_rear_duty_[rear] = duties[wheel];
            }
            // Match the rear PI slew on rising front duty, without delaying
            // a smaller request or carrying duty across a sign reversal.
            const float front_dt = speed_update_ready_
                ? static_cast<float>(now_us - last_speed_update_us_) * 1e-6f
                : 1.0f / 50.0f;
            for (int wheel = 0; wheel < 2; ++wheel) {
                const float front_step = wheel_config_.max_duty_rise_per_second[wheel] * front_dt;
                const float requested = duties[wheel];
                const float previous = previous_front_duty_[wheel];
                const float prior_magnitude = std::signbit(requested) == std::signbit(previous)
                    ? std::fabs(previous) : 0.0f;
                duties[wheel] = std::copysign(
                    std::min(std::fabs(requested), prior_magnitude + front_step), requested);
                previous_front_duty_[wheel] = duties[wheel];
            }
            last_speed_update_us_ = now_us;
            speed_update_ready_ = true;
        }
        if (!wheel_velocities_are_finite(wheels) ||
            !std::isfinite(duties[0]) || !std::isfinite(duties[1]) ||
            !std::isfinite(duties[2]) || !std::isfinite(duties[3])) {
            last_stop_reason_ = stop_all(StopReason::kInvalidCommand);
            return last_stop_reason_;
        }

        // Normalise into the [-1, 1] duty the IMotors contract expects. The
        // mapping from duty to actual wheel speed is not linear on a real
        // gearmotor; closing that gap is Phase 3's PID, not this layer's job.
        if (!motors_.set_velocity(0, duties[0]) ||
            !motors_.set_velocity(1, duties[1]) ||
            !motors_.set_velocity(2, duties[2]) ||
            !motors_.set_velocity(3, duties[3])) {
            stop_all(StopReason::kMotorIoFailure);
            last_stop_reason_ = StopReason::kMotorIoFailure;
            return last_stop_reason_;
        }

        last_stop_reason_ = StopReason::kNone;
        return StopReason::kNone;
    }

    StopReason last_stop_reason() const { return last_stop_reason_; }
    bool agent_connected() const { return agent_connected_; }
    bool stop_attempted() const { return stop_attempted_; }

private:
    void reset_wheel_velocity_state() {
        wheel_left_pid_.reset();
        wheel_right_pid_.reset();
        previous_front_duty_[0] = previous_front_duty_[1] = 0.0f;
        previous_rear_duty_[0] = previous_rear_duty_[1] = 0.0f;
        previous_setpoint_[0] = previous_setpoint_[1] = 0.0f;
        stall_timing_[0] = stall_timing_[1] = false;
        speed_update_ready_ = false;
    }

    StopReason latch_wheel_fault(StopReason reason) {
        wheel_fault_latched_ = true;
        wheel_fault_reason_ = reason;
        last_stop_reason_ = stop_all(reason);
        return last_stop_reason_;
    }

    // Adds the gyro yaw-rate correction while a nonzero command is followed.
    TwistCmd yaw_corrected(const TwistCmd& command, uint32_t now_us) {
        const float dt = have_last_update_
            ? static_cast<float>(now_us - last_update_us_) * 1e-6f : 0.0f;
        last_update_us_ = now_us;
        have_last_update_ = true;
        const bool still = command.vx == 0.0f && command.vy == 0.0f && command.wz == 0.0f;
        // A gap longer than a few cycles makes the derivative and integral stale.
        if (!yaw_config_.enabled || !measured_wz_valid_ || still || dt <= 0.0f || dt > 0.1f) {
            yaw_pid_.reset();
            return command;
        }
        TwistCmd corrected = command;
        corrected.wz += yaw_pid_.compute(command.wz, measured_wz_, dt);
        return corrected;
    }

    StopReason stop_all(StopReason requested_reason) {
        yaw_pid_.reset();
        have_last_update_ = false;
        reset_wheel_velocity_state();
        stop_attempted_ = true;
        return motors_.stop_all() ? requested_reason
                                  : StopReason::kMotorIoFailure;
    }

    StopReason evaluate(uint32_t now_us) const {
        // Ordered most-fundamental first, so the reported reason names the
        // root cause rather than a symptom of it.
        if (!hardware_measured_ || !configuration_is_valid()) {
            return StopReason::kHardwareNotMeasured;
        }
        if (!wheel_control_config_is_valid()) {
            return StopReason::kInvalidWheelControlConfig;
        }
        if (!agent_connected_) {
            return StopReason::kAgentDisconnected;
        }
        if (!has_command_) {
            return StopReason::kNeverCommanded;
        }
        // Unsigned subtraction is deliberate: it stays correct across the
        // ~71 minute wrap of a 32-bit microsecond counter, which a signed
        // comparison against now_us would not.
        if (now_us - last_command_us_ >= kCommandTimeoutUs) {
            return StopReason::kCommandTimeout;
        }
        if (!twist_is_finite(command_)) {
            return StopReason::kInvalidCommand;
        }
        return StopReason::kNone;
    }

    bool configuration_is_valid() const {
        return std::isfinite(max_wheel_velocity_) && max_wheel_velocity_ > 0.0f &&
               kinematics_.geometry_is_valid();
    }

    bool wheel_control_config_is_valid() const {
        return !wheel_config_.enabled ||
            (std::isfinite(wheel_config_.kp) && wheel_config_.kp >= 0.0f &&
             std::isfinite(wheel_config_.ki) && wheel_config_.ki >= 0.0f &&
             std::isfinite(wheel_config_.kd) && wheel_config_.kd >= 0.0f &&
             std::isfinite(wheel_config_.max_correction_duty) &&
             wheel_config_.max_correction_duty >= 0.0f &&
             wheel_config_.max_correction_duty <= 1.0f &&
             std::isfinite(wheel_config_.max_duty_slew_per_second) &&
             wheel_config_.max_duty_slew_per_second > 0.0f &&
             std::all_of(wheel_config_.max_duty_rise_per_second.begin(),
                         wheel_config_.max_duty_rise_per_second.end(),
                         [](float rate) { return std::isfinite(rate) && rate > 0.0f; }) &&
             wheel_config_.stall_timeout_us > 0 &&
             std::isfinite(wheel_config_.minimum_setpoint_mps) &&
             wheel_config_.minimum_setpoint_mps >= 0.0f &&
             std::isfinite(wheel_config_.motion_threshold_mps) &&
             wheel_config_.motion_threshold_mps >= 0.0f &&
             std::isfinite(wheel_config_.startup_duty_cap) &&
             wheel_config_.startup_duty_cap >= 0.0f &&
             wheel_config_.startup_duty_cap <= 1.0f &&
             std::isfinite(wheel_config_.startup_duty_ramp_per_second) &&
             wheel_config_.startup_duty_ramp_per_second > 0.0f);
    }

    IMotors& motors_;
    MecanumKinematics kinematics_;
    float max_wheel_velocity_;
    bool hardware_measured_;

    TwistCmd command_{0.0f, 0.0f, 0.0f};
    uint32_t last_command_us_ = 0;
    bool has_command_ = false;
    bool agent_connected_ = false;
    StopReason last_stop_reason_ = StopReason::kNeverCommanded;
    bool stop_attempted_ = false;

    MotorFeedforward feedforward_{};
    YawRateLoopConfig yaw_config_{};
    PidController yaw_pid_{0.0f, 0.0f, 0.0f};
    float measured_wz_ = 0.0f;
    bool measured_wz_valid_ = false;
    uint32_t last_update_us_ = 0;
    bool have_last_update_ = false;
    WheelVelocityLoopConfig wheel_config_{};
    PidController wheel_left_pid_{0.0f, 0.0f, 0.0f};
    PidController wheel_right_pid_{0.0f, 0.0f, 0.0f};
    float measured_rear_left_mps_ = 0.0f;
    float measured_rear_right_mps_ = 0.0f;
    bool measured_wheels_valid_ = false;
    float previous_front_duty_[2] = {0.0f, 0.0f};
    float previous_rear_duty_[2] = {0.0f, 0.0f};
    float previous_setpoint_[2] = {0.0f, 0.0f};
    uint32_t stall_started_us_[2] = {0, 0};
    bool stall_timing_[2] = {false, false};
    uint32_t last_speed_update_us_ = 0;
    bool speed_update_ready_ = false;
    uint8_t command_source_ = 0;
    bool wheel_fault_latched_ = false;
    StopReason wheel_fault_reason_ = StopReason::kWheelStall;
};
