#pragma once

#include <cmath>

// Odometry: integrate pose from wheel velocities and IMU gyro
// 
// State: [x, y, theta]
// Inputs:
//   - wheel_velocities: v0, v1, v2, v3 from encoders (m/s)
//   - gyro_z: angular velocity from IMU (rad/s)
//   - dt: time step (s)

struct Pose {
    float x;        // [m] in world frame
    float y;        // [m]
    float theta;    // [rad] yaw angle (0 = forward, pi/2 = left turn)
};

class Odometry {
public:
    // Constructor: initialize with forward kinematics geometry
    // Lx = half chassis length, Ly = half chassis width
    // wheel_radius = radius of wheels (to convert encoder ticks to distance)
    Odometry(float Lx, float Ly, float wheel_radius, float ticks_per_rev)
        : Lx_(Lx), Ly_(Ly), wheel_radius_(wheel_radius), ticks_per_rev_(ticks_per_rev),
          pose_{0.0f, 0.0f, 0.0f} {}

    // Update pose given wheel encoder velocities and gyro angular velocity
    // Only motors 0 and 1 have encoders. Motors 2 and 3 are open-loop.
    // wz_gyro: angular velocity from IMU (overrides wheel-derived wz)
    void update(float v0, float v1, float wz_gyro, float dt) {
        if (dt <= 0.0f) return;

        // Forward kinematics: wheel velocities -> [vx, vy, wz_wheels]
        // NOTE: We only use wz_gyro (from IMU), not wz_wheels,
        // because the gyro is more stable over time.

        float vx = (v0 + v1) / 2.0f;  // Average of front wheels
        float vy = 0.0f;  // Open-loop, no lateral velocity measured
        float wz = wz_gyro;

        // Integrate pose in body frame, then rotate to world frame
        // Using simple Euler integration (good enough for 50 Hz update)

        // Rotation matrix: Rz(theta)
        float cos_theta = std::cos(pose_.theta);
        float sin_theta = std::sin(pose_.theta);

        // Velocity in world frame
        float vx_world = vx * cos_theta - vy * sin_theta;
        float vy_world = vx * sin_theta + vy * cos_theta;

        // Integrate position
        pose_.x += vx_world * dt;
        pose_.y += vy_world * dt;
        pose_.theta += wz * dt;

        // Wrap theta to [-pi, pi]
        while (pose_.theta > M_PI) pose_.theta -= 2.0f * M_PI;
        while (pose_.theta < -M_PI) pose_.theta += 2.0f * M_PI;
    }

    // Get current pose
    const Pose& get_pose() const { return pose_; }

    // Reset pose to origin
    void reset(float x = 0.0f, float y = 0.0f, float theta = 0.0f) {
        pose_.x = x;
        pose_.y = y;
        pose_.theta = theta;
    }

private:
    float Lx_;
    float Ly_;
    float wheel_radius_;
    float ticks_per_rev_;
    Pose pose_;
};
