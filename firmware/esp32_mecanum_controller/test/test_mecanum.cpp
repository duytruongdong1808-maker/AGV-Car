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

// Test 6: Desaturate wheel velocities without changing their ratios
TEST_F(MecanumKinematicsTest, SaturateWheelVelocities) {
    WheelVelocities wheels{2.0f, -1.5f, 1.0f, -2.5f};
    WheelVelocities saturated = saturate_wheel_velocities(wheels, 1.0f);

    // The peak is 2.5, so every wheel is multiplied by 1/2.5.  Independent
    // clipping would change the requested translation/rotation mix.
    EXPECT_NEAR(saturated.v0, 0.8f, 1e-6f);
    EXPECT_NEAR(saturated.v1, -0.6f, 1e-6f);
    EXPECT_NEAR(saturated.v2, 0.4f, 1e-6f);
    EXPECT_NEAR(saturated.v3, -1.0f, 1e-6f);

    EXPECT_NEAR(saturated.v1 / saturated.v0, wheels.v1 / wheels.v0, 1e-6f);
    EXPECT_NEAR(saturated.v2 / saturated.v0, wheels.v2 / wheels.v0, 1e-6f);
    EXPECT_NEAR(saturated.v3 / saturated.v0, wheels.v3 / wheels.v0, 1e-6f);
    EXPECT_LE(std::fabs(saturated.v0), 1.0f);
    EXPECT_LE(std::fabs(saturated.v1), 1.0f);
    EXPECT_LE(std::fabs(saturated.v2), 1.0f);
    EXPECT_LE(std::fabs(saturated.v3), 1.0f);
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

// ============================================================================
// Test 9: Cross-check against ros2_control's mecanum_drive_controller
// ============================================================================
//
// Phase A requires a test that cross-checks this firmware's IK against the
// formula used by ros2_control's mecanum_drive_controller in simulation, as
// the only way to catch a sign/axis-convention bug before real hardware
// exists. This is that test. This is ALSO the test that would have caught
// the InverseOfInverse bug fixed above (that bug was in forward_kinematics,
// which this test does not exercise directly, but a sign inversion in the
// IK wz term below would have failed it immediately).
//
// APPROACH USED: (b), the documented fallback — NOT (a).
//
// Why not (a): (a) asks to pull the actual formula out of ros2_control's
// installed mecanum_drive_controller and assert numeric equality. The
// package as installed at /opt/ros/jazzy (jazzy, apt-installed) ships:
//   - mecanum_drive_controller/mecanum_drive_controller.hpp (class decl only)
//   - mecanum_drive_controller/odometry.hpp (Odometry class decl only,
//     documents wheel arg order front_left/rear_left/rear_right/front_right
//     and confirms sum_of_robot_center_projection_on_X_Y_axis = lx + ly, but
//     declares update()/setWheelsParams() with NO inline body)
//   - lib/libmecanum_drive_controller.so (compiled binary, no source)
// The .cpp implementing the actual IK/FK arithmetic is not shipped with the
// binary package, so there is no source text to compare formulas against or
// quote here. A whole-filesystem search for a checked-out ros2_control
// source tree under this environment likewise found nothing.
//
// Fallback (b): the repo's own Gazebo acceptance test,
// scripts/test/validate_mecanum_motion.sh, already exercises 6 motion cases
// against ground-truth pose from `gz model -p` (not wheel dead-reckoning)
// and is reported green: forward, strafe left, strafe right, yaw CCW, yaw
// CW, and a vx=vy diagonal. That script proves *resultant body motion* is
// correct; it says nothing about individual wheel command signs. This test
// bridges that gap on the firmware side: for each of the same 6 twists, at
// the same simulation geometry (Lx=0.22, Ly=0.23, matching
// config/robot/robot_params.yaml / mecanum_controllers.yaml.in), it asserts
// the SIGN PATTERN of (v0=front_left, v1=front_right, v2=rear_left,
// v3=rear_right) implied by the wheel roller geometry declared in
// ros2_ws/src/vehicle_description/urdf/vehicle.urdf.xacro
// (roller_sign: front_left=+1, front_right=-1, rear_left=-1, rear_right=+1,
// and matching gz:fdir1 friction directions), and by the command-joint
// order in ros2_ws/src/vehicle_control/config/mecanum_controllers.yaml.in
// (front_left, front_right, rear_left, rear_right — the same order as
// v0..v3 here).
//
// This is WEAKER than (a): it verifies our sign convention is
// self-consistent with the URDF's declared roller geometry and reproduces
// the direction pattern of the 6 already-green Gazebo cases; it does NOT
// verify our IK reproduces ros2_control's exact numeric coefficients, and
// it says nothing about whether the real mecanum rollers will physically be
// mounted to match vehicle.urdf.xacro's roller_sign once real hardware
// exists (that is a separate, still-open risk — see the header comment in
// mecanum.h's IK section and the task notes for Việc 2).
TEST_F(MecanumKinematicsTest, CrossCheckRos2ControlSignPattern) {
    // Case 1: forward, vx=+0.30 (validate_mecanum_motion.sh case "1 forward")
    {
        WheelVelocities w = kinematics_.inverse_kinematics({0.30f, 0.0f, 0.0f});
        EXPECT_GT(w.v0, 0.0f);
        EXPECT_GT(w.v1, 0.0f);
        EXPECT_GT(w.v2, 0.0f);
        EXPECT_GT(w.v3, 0.0f);
    }

    // Case 2: strafe left, vy=+0.30 (validate_mecanum_motion.sh case "2 strafe vy=+0.30")
    // front_left roller_sign=+1 -> pulls in (negative); front_right=-1 -> pushes out (positive)
    {
        WheelVelocities w = kinematics_.inverse_kinematics({0.0f, 0.30f, 0.0f});
        EXPECT_LT(w.v0, 0.0f);
        EXPECT_GT(w.v1, 0.0f);
        EXPECT_GT(w.v2, 0.0f);
        EXPECT_LT(w.v3, 0.0f);
    }

    // Case 3: strafe right, vy=-0.30 (validate_mecanum_motion.sh case "3 strafe vy=-0.30")
    // Exact sign mirror of case 2 -- catches inverted roller handedness.
    {
        WheelVelocities w = kinematics_.inverse_kinematics({0.0f, -0.30f, 0.0f});
        EXPECT_GT(w.v0, 0.0f);
        EXPECT_LT(w.v1, 0.0f);
        EXPECT_LT(w.v2, 0.0f);
        EXPECT_GT(w.v3, 0.0f);
    }

    // Case 4: yaw CCW, wz=+0.50 (validate_mecanum_motion.sh case "4 yaw wz=+0.50")
    // Left-side wheels (v0, v2) spin one way, right-side (v1, v3) the other.
    {
        WheelVelocities w = kinematics_.inverse_kinematics({0.0f, 0.0f, 0.50f});
        EXPECT_GT(w.v0, 0.0f);
        EXPECT_LT(w.v1, 0.0f);
        EXPECT_GT(w.v2, 0.0f);
        EXPECT_LT(w.v3, 0.0f);
    }

    // Case 5: yaw CW, wz=-0.50 (validate_mecanum_motion.sh case "5 yaw wz=-0.50")
    // Exact sign mirror of case 4.
    {
        WheelVelocities w = kinematics_.inverse_kinematics({0.0f, 0.0f, -0.50f});
        EXPECT_LT(w.v0, 0.0f);
        EXPECT_GT(w.v1, 0.0f);
        EXPECT_LT(w.v2, 0.0f);
        EXPECT_GT(w.v3, 0.0f);
    }

    // Case 6: diagonal, vx=vy=0.20 (validate_mecanum_motion.sh case "6 combo")
    // At vx == vy, v0 = vx - vy and v3 = vx - vy both cancel to exactly zero;
    // v1 = v2 = vx + vy carry all the motion. This is the well-known mecanum
    // "two wheels idle" signature for a pure 45 degree diagonal move, and is
    // a strong, exact (non-inequality) check on the IK coefficients.
    {
        WheelVelocities w = kinematics_.inverse_kinematics({0.20f, 0.20f, 0.0f});
        EXPECT_NEAR(w.v0, 0.0f, 1e-6f);
        EXPECT_NEAR(w.v3, 0.0f, 1e-6f);
        EXPECT_GT(w.v1, 0.0f);
        EXPECT_GT(w.v2, 0.0f);
        EXPECT_FLOAT_EQ(w.v1, w.v2);
    }
}
