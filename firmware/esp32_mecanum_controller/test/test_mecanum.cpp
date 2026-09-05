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

#include <gtest/gtest.h>
#include <cmath>

#include "mecanum/mecanum.h"

// ============================================================================
// Mecanum Kinematics Tests
// ============================================================================
//
// These tests verify that our inverse and forward kinematics match the
// standard mecanum formulas. We do NOT use real hardware parameters here;
// instead we use the simulation's geometry:
//   wheel_base_x = 0.22 m
//   wheel_base_y = 0.23 m
// (These are the half-distances used by the ROS mecanum_drive_controller.)
//
// Why? We're testing FORMULAS and SIGN CONVENTIONS, not actual robot behavior.
// Real parameters (from Phase 3 measurement) are plugged in later at runtime.

class MecanumKinematicsTest : public ::testing::Test {
protected:
    void SetUp() override {
        // Use simulation geometry for consistency with existing tests
        float Lx = 0.22f;   // half chassis_length
        float Ly = 0.23f;   // half chassis_width
        float r = 0.075f;   // wheel radius (from simulation)

        kinematics_ = MecanumKinematics(Lx, Ly, r);
    }

    MecanumKinematics kinematics_{0.22f, 0.23f, 0.075f};
};

// Test 1: Forward motion (pure vx, no rotation)
TEST_F(MecanumKinematicsTest, ForwardMotion) {
    TwistCmd twist{1.0f, 0.0f, 0.0f};  // 1 m/s forward
    WheelVelocities wheels = kinematics_.inverse_kinematics(twist);

    // All 4 wheels should push forward equally
    EXPECT_FLOAT_EQ(wheels.v0, 1.0f);
    EXPECT_FLOAT_EQ(wheels.v1, 1.0f);
    EXPECT_FLOAT_EQ(wheels.v2, 1.0f);
    EXPECT_FLOAT_EQ(wheels.v3, 1.0f);
}

// Test 2: Left motion (pure vy, no rotation)
TEST_F(MecanumKinematicsTest, LeftMotion) {
    TwistCmd twist{0.0f, 1.0f, 0.0f};  // 1 m/s left
    WheelVelocities wheels = kinematics_.inverse_kinematics(twist);

    // Front wheels push left, rear wheels push right (mecanum magic!)
    EXPECT_FLOAT_EQ(wheels.v0, -1.0f);  // front-left pulls in
    EXPECT_FLOAT_EQ(wheels.v1, 1.0f);   // front-right pushes out
    EXPECT_FLOAT_EQ(wheels.v2, 1.0f);   // rear-left pushes out
    EXPECT_FLOAT_EQ(wheels.v3, -1.0f);  // rear-right pulls in
}

// Test 3: Counter-clockwise rotation (pure wz, no translation)
TEST_F(MecanumKinematicsTest, CounterClockwiseRotation) {
    TwistCmd twist{0.0f, 0.0f, 1.0f};  // 1 rad/s CCW
    WheelVelocities wheels = kinematics_.inverse_kinematics(twist);

    // kinematic_scale = Lx + Ly = 0.22 + 0.23 = 0.45
    float scale = kinematics_.get_kinematic_scale();

    // All wheels contribute: -v0 - v1 + v2 + v3 = scale * wz * 4
    EXPECT_FLOAT_EQ(wheels.v0, scale);      // front-left
    EXPECT_FLOAT_EQ(wheels.v1, -scale);     // front-right (opposite)
    EXPECT_FLOAT_EQ(wheels.v2, scale);      // rear-left
    EXPECT_FLOAT_EQ(wheels.v3, -scale);     // rear-right (opposite)
}

// Test 4: Forward-left diagonal
TEST_F(MecanumKinematicsTest, DiagonalForwardLeft) {
    TwistCmd twist{1.0f, 1.0f, 0.0f};  // 1 m/s forward-left
    WheelVelocities wheels = kinematics_.inverse_kinematics(twist);

    // v0 = vx - vy = 1 - 1 = 0
    // v1 = vx + vy = 1 + 1 = 2
    // v2 = vx + vy = 1 + 1 = 2
    // v3 = vx - vy = 1 - 1 = 0
    EXPECT_FLOAT_EQ(wheels.v0, 0.0f);
    EXPECT_FLOAT_EQ(wheels.v1, 2.0f);
    EXPECT_FLOAT_EQ(wheels.v2, 2.0f);
    EXPECT_FLOAT_EQ(wheels.v3, 0.0f);
}

// Test 5: Inverse of forward kinematics
// If we do IK then FK, should get back the original Twist (with small numerical error)
TEST_F(MecanumKinematicsTest, InverseOfInverse) {
    TwistCmd original{0.5f, 0.3f, 0.1f};

    // IK: Twist → wheel velocities
    WheelVelocities wheels = kinematics_.inverse_kinematics(original);

    // FK: wheel velocities → Twist
    TwistCmd recovered = kinematics_.forward_kinematics(wheels);

    // Should match to within floating-point precision
    EXPECT_NEAR(recovered.vx, original.vx, 1e-6f);
    EXPECT_NEAR(recovered.vy, original.vy, 1e-6f);
    EXPECT_NEAR(recovered.wz, original.wz, 1e-6f);
}

// Test 6: Saturate wheel velocities
TEST_F(MecanumKinematicsTest, SaturateWheelVelocities) {
    WheelVelocities wheels{2.0f, -1.5f, 1.0f, -2.5f};
    WheelVelocities saturated = saturate_wheel_velocities(wheels, 1.0f);

    EXPECT_EQ(saturated.v0, 1.0f);    // clamped from 2.0
    EXPECT_EQ(saturated.v1, -1.0f);   // clamped from -1.5
    EXPECT_EQ(saturated.v2, 1.0f);    // unchanged
    EXPECT_EQ(saturated.v3, -1.0f);   // clamped from -2.5
}

// Test 7: Stop command (zero Twist)
TEST_F(MecanumKinematicsTest, StopCommand) {
    TwistCmd twist{0.0f, 0.0f, 0.0f};
    WheelVelocities wheels = kinematics_.inverse_kinematics(twist);

    EXPECT_FLOAT_EQ(wheels.v0, 0.0f);
    EXPECT_FLOAT_EQ(wheels.v1, 0.0f);
    EXPECT_FLOAT_EQ(wheels.v2, 0.0f);
    EXPECT_FLOAT_EQ(wheels.v3, 0.0f);
}

// Test 8: Geometry getters
TEST_F(MecanumKinematicsTest, GeometryAccessors) {
    EXPECT_FLOAT_EQ(kinematics_.get_Lx(), 0.22f);
    EXPECT_FLOAT_EQ(kinematics_.get_Ly(), 0.23f);
    EXPECT_FLOAT_EQ(kinematics_.get_wheel_radius(), 0.075f);
    EXPECT_NEAR(kinematics_.get_kinematic_scale(), 0.45f, 1e-6f);
}
