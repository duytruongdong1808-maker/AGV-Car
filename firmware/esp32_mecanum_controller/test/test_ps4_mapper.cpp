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

#include "teleop/ps4_mapper.h"

namespace {

constexpr float kMaxLinear = 0.35f;
constexpr float kMaxYaw = 1.20f;
constexpr float kInvSqrt2 = 0.70710678118654752440f;

class Ps4MapperTest : public ::testing::Test {
protected:
    Ps4Mapper mapper_{Ps4MapperConfig{12.0f, kMaxLinear, kMaxYaw}};
};

TEST_F(Ps4MapperTest, MapsAllEightDirections) {
    struct Case {
        int left_x;
        int left_y;
        Ps4Direction direction;
        float expected_vx;
        float expected_vy;
    };

    const Case cases[] = {
        {0, 100, Ps4Direction::kForward, kMaxLinear, 0.0f},
        {100, 100, Ps4Direction::kForwardRight,
         kMaxLinear * kInvSqrt2, -kMaxLinear * kInvSqrt2},
        {100, 0, Ps4Direction::kRight, 0.0f, -kMaxLinear},
        {100, -100, Ps4Direction::kRearRight,
         -kMaxLinear * kInvSqrt2, -kMaxLinear * kInvSqrt2},
        {0, -100, Ps4Direction::kRear, -kMaxLinear, 0.0f},
        {-100, -100, Ps4Direction::kRearLeft,
         -kMaxLinear * kInvSqrt2, kMaxLinear * kInvSqrt2},
        {-100, 0, Ps4Direction::kLeft, 0.0f, kMaxLinear},
        {-100, 100, Ps4Direction::kForwardLeft,
         kMaxLinear * kInvSqrt2, kMaxLinear * kInvSqrt2},
    };

    for (const Case& test_case : cases) {
        const Ps4MapResult result =
            mapper_.map_with_details(test_case.left_x, test_case.left_y, 0);
        EXPECT_EQ(result.direction, test_case.direction);
        EXPECT_NEAR(result.twist.vx, test_case.expected_vx, 1e-6f);
        EXPECT_NEAR(result.twist.vy, test_case.expected_vy, 1e-6f);
        EXPECT_FLOAT_EQ(result.twist.wz, 0.0f);
        EXPECT_NEAR(std::hypot(result.twist.vx, result.twist.vy), kMaxLinear,
                    1e-6f);
    }
}

TEST_F(Ps4MapperTest, SectorBoundariesHaveNoAngularGaps) {
    // The input pairs straddle +22.5 degrees from forward.  The first one is
    // below the boundary; the second is above it.
    EXPECT_EQ(mapper_.quantize_direction(40, 97),
              Ps4Direction::kForward);
    EXPECT_EQ(mapper_.quantize_direction(41, 97),
              Ps4Direction::kForwardRight);

    // The mirrored -22.5-degree boundary has the same contiguous convention.
    EXPECT_EQ(mapper_.quantize_direction(-40, 97),
              Ps4Direction::kForward);
    EXPECT_EQ(mapper_.quantize_direction(-41, 97),
              Ps4Direction::kForwardLeft);

    // Exact sector centers remain stable at all eight compass directions.
    const int centers[][2] = {
        {0, 100}, {100, 100}, {100, 0}, {100, -100},
        {0, -100}, {-100, -100}, {-100, 0}, {-100, 100},
    };
    for (int i = 0; i < 8; ++i) {
        EXPECT_EQ(mapper_.quantize_direction(centers[i][0], centers[i][1]),
                  static_cast<Ps4Direction>(i + 1));
    }
}

TEST_F(Ps4MapperTest, DeadzoneIsTwelvePercentAndRemapsSmoothly) {
    const Ps4MapResult at_deadzone = mapper_.map_with_details(0, 12, 0);
    EXPECT_EQ(at_deadzone.direction, Ps4Direction::kStopped);
    EXPECT_FLOAT_EQ(at_deadzone.translation_speed_mps, 0.0f);
    EXPECT_FLOAT_EQ(at_deadzone.twist.vx, 0.0f);

    const Ps4MapResult just_outside = mapper_.map_with_details(0, 13, 0);
    EXPECT_GT(just_outside.translation_speed_mps, 0.0f);
    EXPECT_LT(just_outside.translation_speed_mps, kMaxLinear * 0.03f);
    EXPECT_NEAR(just_outside.translation_speed_mps,
                kMaxLinear * (1.0f / 88.0f), 1e-6f);

    const Ps4MapResult full = mapper_.map_with_details(0, 100, 0);
    EXPECT_FLOAT_EQ(full.translation_speed_mps, kMaxLinear);
    EXPECT_FLOAT_EQ(full.twist.vx, kMaxLinear);
}

TEST_F(Ps4MapperTest, DiagonalMagnitudeNeverExceedsStraightMagnitude) {
    const Ps4MapResult result = mapper_.map_with_details(70, 70, 0);
    EXPECT_EQ(result.direction, Ps4Direction::kForwardRight);
    EXPECT_NEAR(result.twist.vx, -result.twist.vy, 1e-6f);
    EXPECT_NEAR(std::hypot(result.twist.vx, result.twist.vy),
                result.translation_speed_mps, 1e-6f);
    EXPECT_LE(result.translation_speed_mps, kMaxLinear);
}

TEST_F(Ps4MapperTest, RightStickLeftIsCounterClockwiseAndRightIsClockwise) {
    const Ps4MapResult left = mapper_.map_with_details(0, 0, -100);
    const Ps4MapResult right = mapper_.map_with_details(0, 0, 100);

    EXPECT_FLOAT_EQ(left.twist.wz, kMaxYaw);
    EXPECT_FLOAT_EQ(right.twist.wz, -kMaxYaw);
    EXPECT_FLOAT_EQ(mapper_.map(0, 0, 12).wz, 0.0f);
    EXPECT_LT(mapper_.map(0, 0, 13).wz, 0.0f);
}

TEST_F(Ps4MapperTest, TranslationAndRotationAreSimultaneous) {
    const Ps4MapResult result = mapper_.map_with_details(100, 100, -50);

    EXPECT_EQ(result.direction, Ps4Direction::kForwardRight);
    EXPECT_GT(result.twist.vx, 0.0f);
    EXPECT_LT(result.twist.vy, 0.0f);
    EXPECT_GT(result.twist.wz, 0.0f);
    EXPECT_NEAR(result.twist.wz,
                kMaxYaw * ((50.0f - 12.0f) / 88.0f), 1e-6f);
}

}  // namespace
