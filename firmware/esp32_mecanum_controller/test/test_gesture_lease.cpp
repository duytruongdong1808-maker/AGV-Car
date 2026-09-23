#include <gtest/gtest.h>

#include "teleop/gesture_lease.h"

TEST(GestureLeaseTest, RequiresCalibrationDriverHeartbeatAndNoPs4ToArm) {
    GestureLease lease;

    EXPECT_EQ(lease.arm(100, false, true, true, false),
              GestureLease::ArmResult::kCalibrationLocked);
    EXPECT_FALSE(lease.armed());
    EXPECT_EQ(lease.arm(100, true, false, true, false),
              GestureLease::ArmResult::kMotorDriverUnavailable);
    EXPECT_EQ(lease.arm(100, true, true, false, false),
              GestureLease::ArmResult::kHeartbeatUnavailable);
    ASSERT_TRUE(lease.select_mode(GestureLease::ControlMode::kCamera, false));
    ASSERT_EQ(lease.arm(100, true, true, true, false),
              GestureLease::ArmResult::kArmed);
    EXPECT_EQ(lease.arm(200, true, true, true, true),
              GestureLease::ArmResult::kPs4Priority);
    EXPECT_FALSE(lease.armed());
}

TEST(GestureLeaseTest, StartsInPs4ModeAndRequiresExplicitCameraModeToArm) {
    GestureLease lease;

    EXPECT_EQ(lease.mode(), GestureLease::ControlMode::kPs4);
    EXPECT_EQ(lease.arm(100, true, true, true, false),
              GestureLease::ArmResult::kCameraModeRequired);
    EXPECT_FALSE(lease.armed());
    EXPECT_FALSE(lease.select_mode(GestureLease::ControlMode::kCamera, true));
    EXPECT_EQ(lease.mode(), GestureLease::ControlMode::kPs4);
}

TEST(GestureLeaseTest, OneFingerMovesForwardAtHalfTeleopSpeed) {
    GestureLease lease;
    ASSERT_TRUE(lease.select_mode(GestureLease::ControlMode::kCamera, false));
    ASSERT_EQ(lease.arm(100, true, true, true, false),
              GestureLease::ArmResult::kArmed);

    ASSERT_TRUE(lease.set_finger_count(1, 200, false));
    EXPECT_FLOAT_EQ(lease.command().vx,
                    0.5f * orc_profile::kTeleopMaxLinearMps);
    EXPECT_EQ(lease.finger_count(), 1);
}

TEST(GestureLeaseTest, TwoFingersMoveBackwardAtHalfTeleopSpeed) {
    GestureLease lease;
    ASSERT_TRUE(lease.select_mode(GestureLease::ControlMode::kCamera, false));
    ASSERT_EQ(lease.arm(100, true, true, true, false),
              GestureLease::ArmResult::kArmed);

    ASSERT_TRUE(lease.set_finger_count(2, 200, false));
    EXPECT_FLOAT_EQ(lease.command().vx,
                    -0.5f * orc_profile::kTeleopMaxLinearMps);
    EXPECT_EQ(lease.finger_count(), 2);
}

TEST(GestureLeaseTest, ZeroOrUnrecognizedCountStopsWithoutDisarming) {
    GestureLease lease;
    ASSERT_TRUE(lease.select_mode(GestureLease::ControlMode::kCamera, false));
    ASSERT_EQ(lease.arm(100, true, true, true, false),
              GestureLease::ArmResult::kArmed);
    ASSERT_TRUE(lease.set_finger_count(1, 200, false));

    ASSERT_TRUE(lease.set_finger_count(0, 300, false));
    EXPECT_FLOAT_EQ(lease.command().vx, 0.0f);
    EXPECT_TRUE(lease.armed());
    ASSERT_TRUE(lease.set_finger_count(5, 400, false));
    EXPECT_FLOAT_EQ(lease.command().vx, 0.0f);
    EXPECT_EQ(lease.finger_count(), 0);
    EXPECT_TRUE(lease.armed());
}

TEST(GestureLeaseTest, WirelessLeaseExpiresAndDisarmsAtHalfSecond) {
    GestureLease lease;
    ASSERT_TRUE(lease.select_mode(GestureLease::ControlMode::kCamera, false));
    ASSERT_EQ(lease.arm(100, true, true, true, false),
              GestureLease::ArmResult::kArmed);
    ASSERT_TRUE(lease.set_finger_count(1, 200, false));

    EXPECT_TRUE(lease.update(200 + GestureLease::kTimeoutUs - 1, false));
    EXPECT_FALSE(lease.update(200 + GestureLease::kTimeoutUs, false));
    EXPECT_FLOAT_EQ(lease.command().vx, 0.0f);
    EXPECT_FALSE(lease.armed());
}

TEST(GestureLeaseTest, Ps4InputPreemptsAndDisarmsCameraControl) {
    GestureLease lease;
    ASSERT_TRUE(lease.select_mode(GestureLease::ControlMode::kCamera, false));
    ASSERT_EQ(lease.arm(100, true, true, true, false),
              GestureLease::ArmResult::kArmed);
    ASSERT_TRUE(lease.set_finger_count(1, 200, false));

    EXPECT_FALSE(lease.update(300, true));
    EXPECT_FALSE(lease.armed());
    EXPECT_FALSE(lease.set_finger_count(2, 400, false));
    EXPECT_FLOAT_EQ(lease.command().vx, 0.0f);
    EXPECT_EQ(lease.mode(), GestureLease::ControlMode::kPs4);
}

TEST(GestureLeaseTest, SelectingPs4ModeStopsAndDisarmsCameraMotion) {
    GestureLease lease;
    ASSERT_TRUE(lease.select_mode(GestureLease::ControlMode::kCamera, false));
    ASSERT_EQ(lease.arm(100, true, true, true, false),
              GestureLease::ArmResult::kArmed);
    ASSERT_TRUE(lease.set_finger_count(1, 200, false));

    ASSERT_TRUE(lease.select_mode(GestureLease::ControlMode::kPs4, false));
    EXPECT_FALSE(lease.armed());
    EXPECT_EQ(lease.mode(), GestureLease::ControlMode::kPs4);
    EXPECT_FLOAT_EQ(lease.command().vx, 0.0f);
    EXPECT_FALSE(lease.set_finger_count(1, 300, false));
}
