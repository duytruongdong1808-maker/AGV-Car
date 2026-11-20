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

// ============================================================================
// Mecanum Kinematics
// ============================================================================
//
// Four-wheel mecanum drive with the ORC chassis roller/motor sign convention.
// Inverse kinematics: Twist (vx, vy, wz) → 4 wheel velocities
// Forward kinematics: 4 wheel velocities → Twist
//
// Layout (top-down view):
//
//      [0]          [1]
//   front_left   front_right
//
//      [2]          [3]
//   rear_left    rear_right
//
// Coordinate system:
//   x = forward (from rear to front)
//   y = left
//   z = up (rotation is right-hand rule, wz > 0 = counter-clockwise)
//
// The key insight: mecanum roller orientation breaks coupling between
// translation and rotation — you can move in any x-y direction while
// rotating independently.

struct TwistCmd {
    float vx;   // [m/s] forward
    float vy;   // [m/s] left
    float wz;   // [rad/s] counter-clockwise rotation
};

struct WheelVelocities {
    float v0;   // [m/s or rad/s] front-left
    float v1;   // [m/s or rad/s] front-right
    float v2;   // [m/s or rad/s] rear-left
    float v3;   // [m/s or rad/s] rear-right
};

inline bool twist_is_finite(const TwistCmd& twist) {
    return std::isfinite(twist.vx) && std::isfinite(twist.vy) &&
           std::isfinite(twist.wz);
}

inline bool wheel_velocities_are_finite(const WheelVelocities& wheels) {
    return std::isfinite(wheels.v0) && std::isfinite(wheels.v1) &&
           std::isfinite(wheels.v2) && std::isfinite(wheels.v3);
}

class MecanumKinematics {
public:
    // Constructor: must provide geometry
    // Lx = half distance front-to-rear (chassis_length / 2)
    // Ly = half distance left-to-right (chassis_width / 2)
    // wheel_radius = radius of wheels (for scaling: linear_vel = wheel_radius * angular_vel)
    MecanumKinematics(float Lx, float Ly, float wheel_radius = 1.0f)
        : Lx_(Lx), Ly_(Ly), wheel_radius_(wheel_radius),
          kinematic_scale_(Lx + Ly) {
        // kinematic_scale = Lx + Ly is the sum used in standard mecanum IK
        // (also called "sum_of_robot_center_projection_on_X_Y_axis" in ROS parlance)
    }

    // ========================================================================
    // INVERSE KINEMATICS: Twist → Wheel velocities
    // ========================================================================
    // Input: desired linear and angular velocity
    // Output: 4 wheel velocities (meters/sec or whatever unit input was in)
    //
    // Formula for this chassis (REP-103 +wz is CCW/left):
    //   v0 =  vx - vy - kinematic_scale * wz   (front-left)
    //   v1 =  vx + vy + kinematic_scale * wz   (front-right)
    //   v2 =  vx + vy - kinematic_scale * wz   (rear-left)
    //   v3 =  vx - vy + kinematic_scale * wz   (rear-right)
    // Standard mecanum vy coefficients: +vy (REP-103 left) strafes left on the
    // robot (verified 2026-11-20 from dashboard strafe). The PS4 stick sign
    // that once made this look mirrored is handled in ps4_mapper.h.
    //
    // Where kinematic_scale = Lx + Ly = half-chassis-length + half-chassis-width
    //
    // Rationale: Each wheel's velocity contribution is:
    //   - linear x: all 4 wheels push forward equally
    //   - linear y: front/rear wheels push left/right (mecanum allows this!)
    //   - rotation: diagonally opposite wheels contribute equally

    WheelVelocities inverse_kinematics(const TwistCmd& twist) const {
        WheelVelocities w;

        const float scale = kinematic_scale_;
        const float vx = twist.vx;
        const float vy = twist.vy;
        const float wz = twist.wz;

        w.v0 = vx - vy - scale * wz;
        w.v1 = vx + vy + scale * wz;
        w.v2 = vx + vy - scale * wz;
        w.v3 = vx - vy + scale * wz;

        return w;
    }

    // ========================================================================
    // FORWARD KINEMATICS: Wheel velocities → Twist
    // ========================================================================
    // Input: 4 wheel velocities (in consistent units)
    // Output: resulting Twist (linear x, y and angular z)
    //
    // Inverse of the IK formula above:
    //   vx = (v0 + v1 + v2 + v3) / 4
    //   vy = (-v0 + v1 + v2 - v3) / 4
    //   wz = (-v0 + v1 - v2 + v3) / (4 * kinematic_scale)
    //
    // The IK wz-coefficients are, in wheel order (v0,v1,v2,v3): -s,+s,-s,+s.
    // The matching combination (-v0 + v1 - v2 + v3) cancels vx and vy and
    // recovers 4s*wz.

    TwistCmd forward_kinematics(const WheelVelocities& wheels) const {
        TwistCmd twist;

        const float scale = kinematic_scale_;
        const float v0 = wheels.v0;
        const float v1 = wheels.v1;
        const float v2 = wheels.v2;
        const float v3 = wheels.v3;

        twist.vx = (v0 + v1 + v2 + v3) / 4.0f;
        twist.vy = (-v0 + v1 + v2 - v3) / 4.0f;

        // Avoid division by zero (should not happen if Lx + Ly > 0)
        if (scale > 1e-6f) {
            twist.wz = (-v0 + v1 - v2 + v3) / (4.0f * scale);
        } else {
            twist.wz = 0.0f;
        }

        return twist;
    }

    // ========================================================================
    // Geometry accessors
    // ========================================================================

    float get_Lx() const { return Lx_; }
    float get_Ly() const { return Ly_; }
    float get_wheel_radius() const { return wheel_radius_; }
    float get_kinematic_scale() const { return kinematic_scale_; }

    // Only Lx/Ly and their sum participate in the current inverse kinematics.
    // Zero on either axis is allowed, but the sum must be finite and positive
    // so forward kinematics never divides by zero.
    bool geometry_is_valid() const {
        return std::isfinite(Lx_) && Lx_ >= 0.0f && std::isfinite(Ly_) &&
               Ly_ >= 0.0f && std::isfinite(kinematic_scale_) &&
               kinematic_scale_ > 0.0f;
    }

private:
    float Lx_;                    // Half distance front-to-rear
    float Ly_;                    // Half distance left-to-right
    float wheel_radius_;          // For reference; not used in IK/FK
    float kinematic_scale_;       // Lx + Ly (precomputed for efficiency)
};

// ============================================================================
// Test helpers (no Arduino dependency)
// ============================================================================

// Compute magnitude of a Twist (useful for monitoring)
inline float twist_magnitude(const TwistCmd& t) {
    return std::sqrt(t.vx * t.vx + t.vy * t.vy + t.wz * t.wz);
}

// Desaturate wheel velocities to [-max_vel, max_vel] while preserving the
// complete four-wheel vector.  Independent per-wheel clamping changes the
// direction of a mecanum command and therefore changes the requested mix of
// translation and rotation.  A single scale factor keeps every wheel ratio
// intact and is the only safe saturation for a combined command.
inline WheelVelocities desaturate_wheel_velocities(
    const WheelVelocities& wheels, float max_vel) {
    if (max_vel <= 0.0f) {
        return {0.0f, 0.0f, 0.0f, 0.0f};
    }

    const float peak = std::fmax(
        std::fmax(std::fabs(wheels.v0), std::fabs(wheels.v1)),
        std::fmax(std::fabs(wheels.v2), std::fabs(wheels.v3)));
    const float scale = peak > max_vel ? max_vel / peak : 1.0f;

    return {wheels.v0 * scale, wheels.v1 * scale, wheels.v2 * scale,
            wheels.v3 * scale};
}

// Keep the historical helper name for callers outside the control loop.  Its
// semantics are intentionally desaturation, not independent clipping.
inline WheelVelocities saturate_wheel_velocities(
    const WheelVelocities& wheels, float max_vel) {
    return desaturate_wheel_velocities(wheels, max_vel);
}
