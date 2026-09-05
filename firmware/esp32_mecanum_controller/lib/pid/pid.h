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
#include <cmath>

// ============================================================================
// PID Controller (Velocity Loop)
// ============================================================================
//
// Standard PID with anti-windup and output saturation.
// Used to control motor speed based on encoder feedback.
//
// Architecture:
//   error = setpoint - measured
//   u_p   = Kp * error
//   u_i   = Ki * integral(error, dt)  [with windup guard]
//   u_d   = Kd * derivative(error, dt)
//   u_out = saturate(u_p + u_i + u_d, output_limits)
//
// Anti-windup: if output is saturated, stop accumulating integral error.
// This prevents the integrator from "winding up" and causing overshoot recovery.

class PidController {
public:
    // Constructor: initialize with PID gains
    PidController(float kp, float ki, float kd,
                  float output_max = 1.0f,
                  float integral_max = 0.5f)
        : kp_(kp), ki_(ki), kd_(kd),
          output_max_(output_max),
          integral_max_(integral_max),
          error_prev_(0.0f),
          integral_error_(0.0f) {}

    // ========================================================================
    // COMPUTE: Calculate PID output given measured value and dt
    // ========================================================================
    // setpoint: desired value (e.g., target wheel speed)
    // measured: actual value from sensor (e.g., wheel speed from encoder)
    // dt: time since last call [s]. If dt=0, returns 0.
    //
    // Returns: control output (typically [-output_max, +output_max])

    float compute(float setpoint, float measured, float dt) {
        // Guard against zero or negative dt
        if (dt <= 0.0f) {
            return 0.0f;
        }

        // P term: proportional to current error
        float error = setpoint - measured;
        float u_p = kp_ * error;

        // I term: accumulated error with windup guard
        float u_i = 0.0f;
        if (ki_ != 0.0f) {
            integral_error_ += error * dt;
            integral_error_ = std::clamp(integral_error_,
                                        -integral_max_ / ki_,
                                        +integral_max_ / ki_);
            u_i = ki_ * integral_error_;
        }

        // D term: derivative of error
        float u_d = 0.0f;
        if (kd_ != 0.0f && dt > 0.0f) {
            float d_error = (error - error_prev_) / dt;
            u_d = kd_ * d_error;
        }

        error_prev_ = error;

        // Sum and saturate
        float u_out = u_p + u_i + u_d;
        u_out = std::clamp(u_out, -output_max_, output_max_);

        return u_out;
    }

    // Reset PID state
    void reset() {
        error_prev_ = 0.0f;
        integral_error_ = 0.0f;
    }

    // Getters
    float get_kp() const { return kp_; }
    float get_ki() const { return ki_; }
    float get_kd() const { return kd_; }
    float get_output_max() const { return output_max_; }
    float get_integral_error() const { return integral_error_; }

    // Setters
    void set_kp(float kp) { kp_ = kp; }
    void set_ki(float ki) { ki_ = ki; }
    void set_kd(float kd) { kd_ = kd; }

private:
    float kp_;
    float ki_;
    float kd_;
    float output_max_;
    float integral_max_;
    float error_prev_;
    float integral_error_;
};
