#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <initializer_list>
#include <utility>

#include "hardware_map.h"
#include "lidar/proximity_guard.h"

namespace {

using proximity::Geometry;
using proximity::Scan;

// The ORC K2 real profile: LiDAR 0.200 m ahead, 0.273 x 0.161 m half box.
const Geometry kGeometry{0.200f, 0.0f, 0.273f, 0.161f};

// One obstacle return at base-frame (x, y), expressed as a LiDAR range.
Scan scan_with_point(float x, float y, const Geometry& geometry = kGeometry) {
    uint16_t ranges[360] = {};
    const float dx = x - geometry.lidar_x_m;
    const float dy = y - geometry.lidar_y_m;
    const float lidar_angle = std::atan2(dy, dx) - geometry.lidar_yaw_rad;
    int slot = static_cast<int>(std::lround(lidar_angle * 180.0f / 3.14159265f));
    slot = (slot % 360 + 360) % 360;
    ranges[slot] = static_cast<uint16_t>(std::lround(std::hypot(dx, dy) * 1000.0f));
    Scan scan;
    proximity::build(ranges, 360, 1000, 1, geometry, scan);
    return scan;
}

Scan scan_with_points(std::initializer_list<std::pair<float, float>> points) {
    Scan scan;
    scan.at_us = 1000;
    scan.seq = 1;
    scan.observed_rays = Scan::kMaxPoints;
    for (const auto& point : points) {
        scan.x[scan.count] = point.first;
        scan.y[scan.count] = point.second;
        ++scan.count;
    }
    return scan;
}

TEST(ProximityGuard, BuildDropsUnknownSelfAndFarReturns) {
    uint16_t ranges[360] = {};
    ranges[0] = 500;    // 0.70 m ahead of base: kept
    ranges[180] = 150;  // lands on the body at x=0.05: self
    ranges[90] = 3000;  // 3 m to the left: far
    Scan scan;
    EXPECT_EQ(proximity::build(ranges, 360, 42, 7, kGeometry, scan), 1);
    EXPECT_EQ(scan.at_us, 42u);
    EXPECT_EQ(scan.seq, 7u);
    EXPECT_NEAR(scan.x[0], 0.70f, 1e-3f);
    EXPECT_NEAR(scan.y[0], 0.0f, 1e-3f);
}

TEST(ProximityGuard, BuildRotatesByMountYaw) {
    const Geometry geometry{0.200f, 0.0f, 0.273f, 0.161f, -0.14f};
    uint16_t ranges[360] = {};
    ranges[0] = 600;
    Scan scan;
    ASSERT_EQ(proximity::build(ranges, 360, 42, 7, geometry, scan), 1);
    EXPECT_NEAR(scan.x[0], 0.7941f, 1e-3f);
    EXPECT_NEAR(scan.y[0], -0.0837f, 1e-3f);
}

TEST(ProximityGuard, StopsForwardMotionIntoCloseObstacleOnly) {
    const Scan near = scan_with_point(0.273f + 0.20f, 0.0f);  // 0.20 m ahead of the nose
    const Scan far = scan_with_point(0.273f + 0.40f, 0.0f);
    EXPECT_TRUE(proximity::blocks(near, {0.1f, 0, 0}, kGeometry));
    EXPECT_FALSE(proximity::blocks(far, {0.1f, 0, 0}, kGeometry));
}

TEST(ProximityGuard, StopDistanceUsesConservativeMinimumAndReactionTime) {
    EXPECT_FLOAT_EQ(proximity::stop_distance(0.10f, kGeometry), 0.40f);
    EXPECT_FLOAT_EQ(proximity::stop_distance(0.25f, kGeometry), 0.45f);
}

TEST(ProximityGuard, StopDistanceGrowsAt035) {
    EXPECT_NEAR(proximity::stop_distance(0.35f, kGeometry), 0.51f, 1e-4f);
}

TEST(ProximityGuard, ConservativeClearanceBlocksAtBothSpeedsFor027Gap) {
    const Scan obstacle = scan_with_point(0.273f + 0.27f, 0.0f);
    EXPECT_TRUE(proximity::blocks(obstacle, {0.35f, 0, 0}, kGeometry));
    EXPECT_TRUE(proximity::blocks(obstacle, {0.10f, 0, 0}, kGeometry));
}

TEST(ProximityGuard, MotionAwayOrPastTheObstacleIsAllowed) {
    const Scan ahead = scan_with_point(0.273f + 0.10f, 0.0f);
    EXPECT_FALSE(proximity::blocks(ahead, {-0.1f, 0, 0}, kGeometry));  // reversing away
    EXPECT_FALSE(proximity::blocks(ahead, {0, 0, 0}, kGeometry));      // holding still
    // A point beside the corridor does not block driving straight on.
    const Scan beside = scan_with_point(0.40f, 0.161f + 0.10f);
    EXPECT_FALSE(proximity::blocks(beside, {0.1f, 0, 0}, kGeometry));
}

TEST(ProximityGuard, FrontAndSideWallsAllowReverseThroughClearRear) {
    const Scan corner = scan_with_points({
        {0.60f, 0.0f}, {0.10f, 0.40f}, {0.10f, -0.40f},
    });
    EXPECT_TRUE(proximity::blocks(corner, {0.1f, 0.0f, 0.0f}, kGeometry));
    EXPECT_TRUE(proximity::blocks(corner, {0.0f, 0.1f, 0.0f}, kGeometry));
    EXPECT_TRUE(proximity::blocks(corner, {0.0f, -0.1f, 0.0f}, kGeometry));
    EXPECT_FALSE(proximity::blocks(corner, {-0.1f, 0.0f, 0.0f}, kGeometry));
}

TEST(ProximityGuard, RearObstacleBlocksReverseWhileFrontEscapeRemainsClear) {
    const Scan rear = scan_with_points({{-0.60f, 0.0f}});
    EXPECT_TRUE(proximity::blocks(rear, {-0.1f, 0.0f, 0.0f}, kGeometry));
    EXPECT_FALSE(proximity::blocks(rear, {0.1f, 0.0f, 0.0f}, kGeometry));
}

TEST(ProximityGuard, SideWallAllowsOnlyLongitudinalMotionInNarrowCorridor) {
    const Scan corridor = scan_with_points({{0.0f, 0.20f}, {0.0f, -0.20f}});
    EXPECT_FALSE(proximity::blocks(corridor, {0.1f, 0.0f, 0.0f}, kGeometry));
    EXPECT_FALSE(proximity::blocks(corridor, {-0.1f, 0.0f, 0.0f}, kGeometry));
    EXPECT_TRUE(proximity::blocks(corridor, {0.0f, 0.1f, 0.0f}, kGeometry));
    EXPECT_TRUE(proximity::blocks(corridor, {0.0f, -0.1f, 0.0f}, kGeometry));
}

TEST(ProximityGuard, WallsInEveryDirectionBlockTranslation) {
    const Scan blocked = scan_with_points({
        {0.47f, 0.0f}, {-0.47f, 0.0f}, {0.0f, 0.36f}, {0.0f, -0.36f},
    });
    EXPECT_TRUE(proximity::blocks(blocked, {0.1f, 0.0f, 0.0f}, kGeometry));
    EXPECT_TRUE(proximity::blocks(blocked, {-0.1f, 0.0f, 0.0f}, kGeometry));
    EXPECT_TRUE(proximity::blocks(blocked, {0.0f, 0.1f, 0.0f}, kGeometry));
    EXPECT_TRUE(proximity::blocks(blocked, {0.0f, -0.1f, 0.0f}, kGeometry));
}

TEST(ProximityGuard, StrafeUsesTheSideExtent) {
    const Scan left = scan_with_point(0.0f, 0.161f + 0.15f);
    EXPECT_TRUE(proximity::blocks(left, {0, 0.1f, 0}, kGeometry));
    EXPECT_FALSE(proximity::blocks(left, {0, -0.1f, 0}, kGeometry));
    EXPECT_FALSE(proximity::blocks(left, {0.1f, 0, 0}, kGeometry));
}

TEST(ProximityGuard, DiagonalMotionChecksTheRotatedCorridor) {
    const Scan front_left = scan_with_point(0.40f, 0.30f);
    EXPECT_TRUE(proximity::blocks(front_left, {0.07f, 0.07f, 0}, kGeometry));
    EXPECT_FALSE(proximity::blocks(front_left, {0.07f, -0.07f, 0}, kGeometry));
}

TEST(ProximityGuard, TurningChecksTheSweptCircle) {
    // Inside the corner sweep (r ~0.317 m + margin) but outside the box.
    const Scan corner = scan_with_point(0.20f, 0.161f + 0.08f);
    EXPECT_TRUE(proximity::blocks(corner, {0, 0, 0.3f}, kGeometry));
    const Scan clear = scan_with_point(0.0f, 0.161f + 0.30f);
    EXPECT_FALSE(proximity::blocks(clear, {0, 0, 0.3f}, kGeometry));
}

TEST(ProximityGuard, RealProfileYawPreservesObstacleDirections) {
    const Geometry geometry{
        orc_robot_config::lidar_offset_x, orc_robot_config::lidar_offset_y,
        orc_robot_config::footprint_half_length, orc_robot_config::footprint_half_width,
        orc_robot_config::lidar_offset_yaw};
    const Scan front = scan_with_point(geometry.half_length_m + 0.20f, 0.0f, geometry);
    const Scan rear = scan_with_point(-geometry.half_length_m - 0.20f, 0.0f, geometry);
    const Scan left = scan_with_point(0.0f, geometry.half_width_m + 0.15f, geometry);
    const Scan right = scan_with_point(0.0f, -geometry.half_width_m - 0.15f, geometry);
    const Scan diagonal = scan_with_point(0.40f, 0.30f, geometry);

    EXPECT_TRUE(proximity::blocks(front, {0.1f, 0.0f, 0.0f}, geometry));
    EXPECT_FALSE(proximity::blocks(front, {-0.1f, 0.0f, 0.0f}, geometry));
    EXPECT_TRUE(proximity::blocks(rear, {-0.1f, 0.0f, 0.0f}, geometry));
    EXPECT_FALSE(proximity::blocks(rear, {0.1f, 0.0f, 0.0f}, geometry));
    EXPECT_TRUE(proximity::blocks(left, {0.0f, 0.1f, 0.0f}, geometry));
    EXPECT_FALSE(proximity::blocks(left, {0.0f, -0.1f, 0.0f}, geometry));
    EXPECT_TRUE(proximity::blocks(right, {0.0f, -0.1f, 0.0f}, geometry));
    EXPECT_FALSE(proximity::blocks(right, {0.0f, 0.1f, 0.0f}, geometry));
    EXPECT_TRUE(proximity::blocks(diagonal, {0.07f, 0.07f, 0.0f}, geometry));
    EXPECT_FALSE(proximity::blocks(diagonal, {0.07f, -0.07f, 0.0f}, geometry));
}

TEST(ProximityGuard, CombinedTranslationAndRotationChecksTheSweptFootprint) {
    const Scan corner = scan_with_points({{0.0f, 0.20f}});
    EXPECT_FALSE(proximity::blocks(corner, {0.1f, 0.0f, 0.0f}, kGeometry));
    EXPECT_TRUE(proximity::blocks(corner, {0.1f, 0.0f, 0.3f}, kGeometry));
}

TEST(ProximityGuard, RotationOnlyUnchanged) {
    const Scan corner = scan_with_point(0.20f, 0.161f + 0.08f);
    const Scan ahead = scan_with_point(0.273f + 0.30f, 0.0f);
    EXPECT_TRUE(proximity::blocks(corner, {0, 0, 0.5f}, kGeometry));
    EXPECT_FALSE(proximity::blocks(ahead, {0, 0, 0.5f}, kGeometry));
}

TEST(ProximityGuard, EmptyScanNeverBlocks) {
    const Scan empty{};
    EXPECT_FALSE(proximity::blocks(empty, {0.1f, 0.1f, 0.3f}, kGeometry));
}

}  // namespace

TEST(ProximityGuardExtraBuffer, OptionalMarginOnlyIncreasesExistingClearance) {
    proximity::ExtraBuffer buffer;
    const proximity::Geometry geometry{0.200f, 0.0f, 0.273f, 0.161f};
    EXPECT_EQ(buffer.centimeters(), 10);
    EXPECT_FALSE(buffer.enabled());
    EXPECT_FLOAT_EQ(proximity::stop_distance(0.35f, geometry, buffer.meters()), 0.51f);
    ASSERT_TRUE(buffer.configure(true, 20));
    EXPECT_NEAR(proximity::stop_distance(0.35f, geometry, buffer.meters()), 0.71f, 1e-5f);
    EXPECT_FALSE(buffer.configure(false, 21));
    EXPECT_TRUE(buffer.enabled());
    EXPECT_EQ(buffer.centimeters(), 20);
    ASSERT_TRUE(buffer.configure(false, 20));
    EXPECT_FLOAT_EQ(proximity::stop_distance(0.1f, geometry, buffer.meters()), 0.40f);
}

TEST(ProximityGuardExtraBuffer, TriangleRequiresReleaseAndDoesNotRepeat) {
    proximity::ExtraBuffer buffer;
    buffer.observe_triangle(true, true);
    EXPECT_FALSE(buffer.enabled());
    buffer.observe_triangle(true, false);
    buffer.observe_triangle(true, true);
    EXPECT_TRUE(buffer.enabled());
    buffer.observe_triangle(true, true);
    EXPECT_TRUE(buffer.enabled());
    buffer.observe_triangle(false, true);
    buffer.observe_triangle(true, true);
    EXPECT_TRUE(buffer.enabled());
    buffer.observe_triangle(true, false);
    buffer.observe_triangle(true, true);
    EXPECT_FALSE(buffer.enabled());
}

TEST(ProximityGuardExtraBuffer, OffRetainsHardStopAndOnStopsEarlier) {
    const proximity::Geometry geometry{0.200f, 0.0f, 0.273f, 0.161f};
    const auto close = scan_with_point(0.273f + 0.25f, 0.0f);
    const auto near = scan_with_point(0.273f + 0.45f, 0.0f);
    const TwistCmd motion{0.1f, 0.0f, 0.0f};
    EXPECT_TRUE(proximity::blocks(close, motion, geometry, 0.0f));
    EXPECT_TRUE(proximity::blocks(close, motion, geometry, -1.0f));
    EXPECT_FALSE(proximity::blocks(near, motion, geometry, 0.0f));
    EXPECT_TRUE(proximity::blocks(near, motion, geometry, 0.10f));
}
