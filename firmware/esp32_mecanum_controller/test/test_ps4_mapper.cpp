// Copyright 2026 Truong Dong Duy
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.

#include <gtest/gtest.h>

#include "teleop/ps4_mapper.h"

namespace {

constexpr float kMaxLinear = 0.35f;
constexpr float kMaxYaw = 1.20f;

class Ps4MapperTest : public ::testing::Test {
protected:
    Ps4Mapper mapper_{Ps4MapperConfig{12.0f, kMaxLinear, kMaxYaw}};
};

TEST_F(Ps4MapperTest, MapsLeftStickVerticalToStraightMotionOnly) {
    const Ps4MapResult forward = mapper_.map_with_details(0, 100, 0);
    const Ps4MapResult rear = mapper_.map_with_details(0, -100, 0);

    EXPECT_EQ(forward.direction, Ps4Direction::kForward);
    EXPECT_FLOAT_EQ(forward.twist.vx, kMaxLinear);
    EXPECT_FLOAT_EQ(rear.twist.vx, -kMaxLinear);
    EXPECT_FLOAT_EQ(forward.twist.vy, 0.0f);
    EXPECT_FLOAT_EQ(rear.twist.vy, 0.0f);
    EXPECT_FLOAT_EQ(forward.twist.wz, 0.0f);
    EXPECT_FLOAT_EQ(rear.twist.wz, 0.0f);
}

TEST_F(Ps4MapperTest, MapsLeftStickHorizontalToInPlaceTurns) {
    const Ps4MapResult left = mapper_.map_with_details(-100, 0, 0);
    const Ps4MapResult right = mapper_.map_with_details(100, 0, 0);

    EXPECT_EQ(left.direction, Ps4Direction::kTurnLeft);
    EXPECT_EQ(right.direction, Ps4Direction::kTurnRight);
    EXPECT_FLOAT_EQ(left.twist.wz, -kMaxYaw);
    EXPECT_FLOAT_EQ(right.twist.wz, kMaxYaw);
    EXPECT_FLOAT_EQ(left.twist.vx, 0.0f);
    EXPECT_FLOAT_EQ(right.twist.vx, 0.0f);
    EXPECT_FLOAT_EQ(left.twist.vy, 0.0f);
    EXPECT_FLOAT_EQ(right.twist.vy, 0.0f);
}

TEST(Ps4MapperDirectionTest, TurnDirectionCanBeInvertedWithOneConfigValue) {
    Ps4Mapper mapper{Ps4MapperConfig{12.0f, kMaxLinear, kMaxYaw, -1}};

    EXPECT_FLOAT_EQ(mapper.map(-100, 0, 0).wz, kMaxYaw);
    EXPECT_FLOAT_EQ(mapper.map(100, 0, 0).wz, -kMaxYaw);
}

TEST_F(Ps4MapperTest, TurnInputTakesPriorityOverForwardOrReverse) {
    const Ps4MapResult forward_left = mapper_.map_with_details(-100, 100, 0);
    const Ps4MapResult rear_right = mapper_.map_with_details(100, -100, 0);

    EXPECT_EQ(forward_left.direction, Ps4Direction::kTurnLeft);
    EXPECT_EQ(rear_right.direction, Ps4Direction::kTurnRight);
    EXPECT_FLOAT_EQ(forward_left.twist.vx, 0.0f);
    EXPECT_FLOAT_EQ(rear_right.twist.vx, 0.0f);
    EXPECT_FLOAT_EQ(forward_left.twist.vy, 0.0f);
    EXPECT_FLOAT_EQ(rear_right.twist.vy, 0.0f);
}

TEST_F(Ps4MapperTest, RightStickCannotCommandMotion) {
    const Ps4MapResult result = mapper_.map_with_details(0, 0, -100);

    EXPECT_EQ(result.direction, Ps4Direction::kStopped);
    EXPECT_FLOAT_EQ(result.twist.vx, 0.0f);
    EXPECT_FLOAT_EQ(result.twist.vy, 0.0f);
    EXPECT_FLOAT_EQ(result.twist.wz, 0.0f);
}

TEST_F(Ps4MapperTest, DeadzoneAndSpeedRemainSmooth) {
    EXPECT_EQ(mapper_.map_with_details(0, 12, 0).direction,
              Ps4Direction::kStopped);
    EXPECT_EQ(mapper_.map_with_details(12, 0, 0).direction,
              Ps4Direction::kStopped);

    const Ps4MapResult just_forward = mapper_.map_with_details(0, 13, 0);
    const Ps4MapResult just_turning = mapper_.map_with_details(-13, 0, 0);
    EXPECT_NEAR(just_forward.twist.vx, kMaxLinear / 88.0f, 1e-6f);
    EXPECT_NEAR(just_turning.twist.wz, -kMaxYaw / 88.0f, 1e-6f);
}

}  // namespace
