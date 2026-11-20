// Copyright 2026 Truong Dong Duy
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.

#include <gtest/gtest.h>

#include "hardware_map.h"
#include "teleop/ps4_mapper.h"

namespace {

constexpr float kMaxLinear = 0.35f;
constexpr float kMaxYaw = 1.20f;

class Ps4MapperTest : public ::testing::Test {
protected:
    Ps4Mapper mapper_{Ps4MapperConfig{12.0f, kMaxLinear, kMaxYaw}};
};

TEST_F(Ps4MapperTest, MapsIndependentAxesAndAllowsCombinedTranslationAndYaw) {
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

TEST_F(Ps4MapperTest, MapsLeftStickHorizontalToStrafing) {
    // The receiver reports leftX > 0 with the stick pushed left (2026-11-20).
    const Ps4MapResult left = mapper_.map_with_details(100, 0, 0);
    const Ps4MapResult right = mapper_.map_with_details(-100, 0, 0);

    EXPECT_EQ(left.direction, Ps4Direction::kStrafeLeft);
    EXPECT_EQ(right.direction, Ps4Direction::kStrafeRight);
    EXPECT_FLOAT_EQ(left.twist.vy, kMaxLinear);
    EXPECT_FLOAT_EQ(right.twist.vy, -kMaxLinear);
    const Ps4MapResult turning_left = mapper_.map_with_details(0, 0, -100);
    const Ps4MapResult turning_right = mapper_.map_with_details(0, 0, 100);
    EXPECT_FLOAT_EQ(turning_left.twist.wz, kMaxYaw);
    EXPECT_FLOAT_EQ(turning_right.twist.wz, -kMaxYaw);
    const Ps4MapResult combined = mapper_.map_with_details(100, 100, -100);
    EXPECT_EQ(combined.direction, Ps4Direction::kMixed);
    EXPECT_NE(combined.twist.vx, 0.0f);
    EXPECT_NE(combined.twist.vy, 0.0f);
    EXPECT_FLOAT_EQ(combined.twist.wz, kMaxYaw);
    EXPECT_FLOAT_EQ(combined.translation_speed_mps, kMaxLinear);
}

TEST(Ps4MapperDirectionTest, TurnDirectionCanBeInvertedWithOneConfigValue) {
    Ps4Mapper mapper{Ps4MapperConfig{12.0f, kMaxLinear, kMaxYaw, 1}};

    EXPECT_FLOAT_EQ(mapper.map(0, 0, -100).wz, -kMaxYaw);
    EXPECT_FLOAT_EQ(mapper.map(0, 0, 100).wz, kMaxYaw);
}

TEST_F(Ps4MapperTest, CapsDiagonalTranslationVectorAtConfiguredLimit) {
    const Ps4MapResult forward_left = mapper_.map_with_details(100, 100, 0);
    const Ps4MapResult forward_right = mapper_.map_with_details(-100, 100, 0);
    const Ps4MapResult rear_left = mapper_.map_with_details(100, -100, 0);
    const Ps4MapResult rear_right = mapper_.map_with_details(-100, -100, 0);
    EXPECT_EQ(forward_left.direction, Ps4Direction::kForwardLeft);
    EXPECT_EQ(forward_right.direction, Ps4Direction::kForwardRight);
    EXPECT_EQ(rear_left.direction, Ps4Direction::kRearLeft);
    EXPECT_EQ(rear_right.direction, Ps4Direction::kRearRight);
    for (const Ps4MapResult* diagonal :
         {&forward_left, &forward_right, &rear_left, &rear_right}) {
        EXPECT_NEAR(diagonal->translation_speed_mps, kMaxLinear, 1e-6f);
        EXPECT_NEAR(std::hypot(diagonal->twist.vx, diagonal->twist.vy),
                    kMaxLinear, 1e-6f);
    }
}

TEST_F(Ps4MapperTest, RightXCommandsYawWithoutTranslation) {
    const Ps4MapResult result = mapper_.map_with_details(0, 0, -100);

    EXPECT_EQ(result.direction, Ps4Direction::kTurnLeft);
    EXPECT_FLOAT_EQ(result.twist.vx, 0.0f);
    EXPECT_FLOAT_EQ(result.twist.vy, 0.0f);
    EXPECT_FLOAT_EQ(result.twist.wz, kMaxYaw);
}

TEST_F(Ps4MapperTest, DeadzoneAndSpeedRemainSmooth) {
    for (const int boundary : {-12, 12}) {
        EXPECT_EQ(mapper_.map_with_details(0, boundary, 0).direction,
                  Ps4Direction::kStopped);
        EXPECT_EQ(mapper_.map_with_details(boundary, 0, 0).direction,
                  Ps4Direction::kStopped);
        EXPECT_EQ(mapper_.map_with_details(0, 0, boundary).direction,
                  Ps4Direction::kStopped);
    }

    const Ps4MapResult just_forward = mapper_.map_with_details(0, 13, 0);
    const Ps4MapResult just_turning = mapper_.map_with_details(0, 0, -13);
    EXPECT_NEAR(just_forward.twist.vx, kMaxLinear / 88.0f, 1e-6f);
    EXPECT_NEAR(just_turning.twist.wz, kMaxYaw / 88.0f, 1e-6f);
}

TEST_F(Ps4MapperTest, ClampsOutOfRangeStickValues) {
    const Ps4MapResult result = mapper_.map_with_details(200, 200, -200);
    EXPECT_FLOAT_EQ(result.twist.vx, kMaxLinear / std::sqrt(2.0f));
    EXPECT_FLOAT_EQ(result.twist.vy, kMaxLinear / std::sqrt(2.0f));
    EXPECT_FLOAT_EQ(result.twist.wz, kMaxYaw);
}

TEST(Ps4MapperBenchTest, HardwareProfileCapsTranslationIncludingDiagonalsAndYaw) {
    Ps4Mapper mapper{Ps4MapperConfig{
        static_cast<float>(orc_profile::kTeleopDeadzonePercent),
        orc_profile::kTeleopMaxLinearMps, orc_profile::kTeleopMaxYawRadps,
        orc_profile::kTeleopTurnDirection}};
    for (int x : {-100, -50, 0, 50, 100}) {
        for (int y : {-100, -50, 0, 50, 100}) {
            for (int yaw : {-100, 0, 100}) {
                const TwistCmd twist = mapper.map(x, y, yaw);
                EXPECT_LE(std::hypot(twist.vx, twist.vy), 0.35f + 1e-6f);
                EXPECT_LE(std::fabs(twist.wz), 1.20f + 1e-6f);
            }
        }
    }
    EXPECT_FLOAT_EQ(mapper.map(0, 100, 0).vx, 0.35f);
    EXPECT_FLOAT_EQ(mapper.map(0, 0, -100).wz, 1.20f);
}

}  // namespace
