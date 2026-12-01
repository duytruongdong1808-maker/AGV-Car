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

#include "vehicle_mppi_critics/visibility_cost.hpp"

using vehicle_mppi_critics::BlindSector;
using vehicle_mppi_critics::blind_distance;
using vehicle_mppi_critics::travels_blind;

TEST(VisibilityCost, ForwardSidewaysAndStraightBackAreVisible)
{
  const BlindSector sector;
  EXPECT_FALSE(travels_blind(0.1F, 0.0F, sector));   // 0 deg
  EXPECT_FALSE(travels_blind(0.0F, 0.1F, sector));   // 90 deg strafe
  EXPECT_FALSE(travels_blind(-0.1F, 0.0F, sector));  // 180 deg, between supports
  EXPECT_FALSE(travels_blind(-0.1F, 0.02F, sector));  // ~169 deg
}

TEST(VisibilityCost, RearDiagonalsOnBothSidesAreBlind)
{
  const BlindSector sector;
  EXPECT_TRUE(travels_blind(-0.07F, 0.07F, sector));   // 135 deg left
  EXPECT_TRUE(travels_blind(-0.07F, -0.07F, sector));  // 135 deg right
  EXPECT_TRUE(travels_blind(-0.034F, 0.094F, sector));  // ~110 deg
}

TEST(VisibilityCost, SlowMotionIsIgnored)
{
  const BlindSector sector;
  EXPECT_FALSE(travels_blind(-0.007F, 0.007F, sector));
}

TEST(VisibilityCost, BlindDistanceIsSpeedTimesDt)
{
  const vehicle_mppi_critics::BlindBounds bounds{BlindSector{}};
  EXPECT_NEAR(blind_distance(-0.06F, 0.08F, 0.05F, bounds), 0.1F * 0.05F, 1e-6F);
  EXPECT_FLOAT_EQ(blind_distance(0.1F, 0.0F, 0.05F, bounds), 0.0F);
}

TEST(VisibilityCost, SectorEdgesAreInclusive)
{
  const BlindSector sector;
  const float rad = 3.14159265F / 180.0F;
  EXPECT_TRUE(travels_blind(0.1F * std::cos(110.0F * rad), 0.1F * std::sin(110.0F * rad), sector));
  EXPECT_TRUE(travels_blind(0.1F * std::cos(159.0F * rad), 0.1F * std::sin(159.0F * rad), sector));
  EXPECT_FALSE(travels_blind(0.1F * std::cos(108.0F * rad), 0.1F * std::sin(108.0F * rad), sector));
  EXPECT_FALSE(travels_blind(0.1F * std::cos(161.0F * rad), 0.1F * std::sin(161.0F * rad), sector));
}
