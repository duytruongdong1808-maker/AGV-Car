#include <gtest/gtest.h>
#include <cstdint>
#include <iostream>

#include "lidar/ros_scan.h"

static void packet(RosScan& scan, uint8_t index, uint32_t at_us,
                   bool include_points = true) {
  scan.packet(index, at_us);
  if (!include_points) {
    return;
  }
  for (uint8_t quad = 0; quad < 4; ++quad) {
    const uint16_t raw_angle = static_cast<uint16_t>(index * 4 + quad);
    // LDS_LDS02RR::init sets cw=true, so the pinned driver callback publishes
    // raw degrees directly. RosScan must not invert the mapping a second time.
    const uint16_t angle = raw_angle;
    scan.point(static_cast<float>(angle), 100.0f + raw_angle,
               1000.0f + raw_angle);
  }
}

static void revolution(RosScan& scan, uint32_t start_us,
                       int omitted_packet = -1) {
  for (uint8_t index = 0; index < RosScan::kPacketCount; ++index) {
    if (index != omitted_packet) {
      packet(scan, index, start_us + static_cast<uint32_t>(index) * 2000);
    }
  }
}

static void remainder(RosScan& scan, uint32_t start_us,
                      int omitted_packet = -1) {
  for (uint8_t index = 1; index < RosScan::kPacketCount; ++index) {
    if (index != omitted_packet) {
      packet(scan, index, start_us + static_cast<uint32_t>(index) * 2000);
    }
  }
}

TEST(LidarAggregation, ReferencePacketAndGeometryScenarios) {
  RosScan scan;
  scan.reset();

  // A startup fragment is published with its known slots; earlier indices
  // stay missing and its span is scaled to one revolution.
  packet(scan, 85, 1000);
  ASSERT_TRUE(!scan.ready());
  packet(scan, 0, 10000);
  ASSERT_TRUE(scan.ready());
  const RosScan::Frame startup = scan.frame();
  ASSERT_TRUE(startup.seq == 1);
  ASSERT_TRUE(startup.packet_count == 1 && startup.missing_packets == 89);
  ASSERT_TRUE(startup.valid_points == 4 && startup.missing_points == 356);
  ASSERT_TRUE(startup.ranges_mm[340] == 440);
  ASSERT_TRUE(startup.scan_time_us == 162000);
  scan.consume();
  for (uint8_t index = 1; index < RosScan::kPacketCount; ++index) {
    packet(scan, index, 10000 + static_cast<uint32_t>(index) * 2000);
  }
  packet(scan, 0, 200000);
  ASSERT_TRUE(scan.ready());
  const RosScan::Frame first = scan.frame();
  ASSERT_TRUE(first.seq == 2);
  ASSERT_TRUE(first.packet_count == 90 && first.missing_packets == 0);
  ASSERT_TRUE(first.valid_points == 360);
  ASSERT_TRUE(first.scan_time_us == 190000);
  ASSERT_TRUE(first.ranges_mm[0] == 100);   // raw angle 0 -> canonical angle 0
  ASSERT_TRUE(first.ranges_mm[1] == 101);   // raw angle 1 -> driver angle 1
  ASSERT_TRUE(first.ranges_mm[359] == 459); // raw angle 359 -> driver angle 359
  ASSERT_TRUE(first.quality[1] == 1001);
  scan.consume();

  // A missing packet leaves its four slots unknown and counts the packet gap.
  remainder(scan, 200000, 50);
  packet(scan, 0, 390000);
  ASSERT_TRUE(scan.ready());
  const RosScan::Frame partial = scan.frame();
  ASSERT_TRUE(partial.seq == 3);
  ASSERT_TRUE(partial.packet_count == 89 && partial.missing_packets == 1);
  ASSERT_TRUE(partial.valid_points == 356);
  ASSERT_TRUE(partial.invalid_points == 0 && partial.missing_points == 4);
  ASSERT_TRUE(partial.ranges_mm[200] == 0);
  ASSERT_TRUE(partial.ranges_mm[203] == 0);
  scan.consume();

  // Losing angle zero at wrap closes the prior scan and publishes the next
  // revolution with slots 0..3 unknown. No cross-scan mix.
  remainder(scan, 390000);
  packet(scan, 1, 580000);
  ASSERT_TRUE(scan.ready());
  ASSERT_TRUE(scan.frame().seq == 4);
  ASSERT_TRUE(scan.frame().valid_points == 360);
  scan.consume();
  for (uint8_t index = 2; index < RosScan::kPacketCount; ++index) {
    packet(scan, index, 582000 + static_cast<uint32_t>(index - 2) * 2000);
  }
  packet(scan, 0, 760000);
  ASSERT_TRUE(scan.ready());
  const RosScan::Frame no_zero = scan.frame();
  ASSERT_TRUE(no_zero.seq == 5);
  ASSERT_TRUE(no_zero.packet_count == 89 && no_zero.missing_packets == 1);
  ASSERT_TRUE(no_zero.valid_points == 356 && no_zero.missing_points == 4);
  ASSERT_TRUE(no_zero.ranges_mm[0] == 0 && no_zero.ranges_mm[3] == 0);
  ASSERT_TRUE(no_zero.ranges_mm[4] == 104);
  ASSERT_TRUE(scan.droppedScans() == 0);
  scan.consume();
  remainder(scan, 760000);
  packet(scan, 0, 940000);
  ASSERT_TRUE(scan.ready());
  ASSERT_TRUE(scan.frame().seq == 6);
  ASSERT_TRUE(scan.frame().valid_points == 360);
  scan.consume();

  // Duplicate and backward packets invalidate the revolution.
  scan.reset();
  for (uint8_t index = 0; index <= 40; ++index) {
    packet(scan, index, 1000 + static_cast<uint32_t>(index) * 2000);
  }
  packet(scan, 40, 82000);  // Duplicate packet index.
  for (uint8_t index = 41; index < RosScan::kPacketCount; ++index) {
    packet(scan, index, 1000 + static_cast<uint32_t>(index) * 2000);
  }
  packet(scan, 0, 181000);
  ASSERT_TRUE(!scan.ready());
  ASSERT_TRUE(scan.droppedScans() == 1);
  for (uint8_t index = 1; index < RosScan::kPacketCount; ++index) {
    packet(scan, index, 181000 + static_cast<uint32_t>(index) * 2000);
  }
  packet(scan, 50, 361000);  // Modulo step 51 is backward, not a wrap.
  for (uint8_t index = 51; index < RosScan::kPacketCount; ++index) {
    packet(scan, index, 361000 + static_cast<uint32_t>(index - 50) * 2000);
  }
  packet(scan, 0, 480000);
  ASSERT_TRUE(!scan.ready());
  ASSERT_TRUE(scan.droppedScans() == 2);

  // Duplicate angle zero is not accepted as a short revolution boundary.
  scan.reset();
  packet(scan, 0, 1000);
  packet(scan, 0, 3000);
  for (uint8_t index = 1; index < RosScan::kPacketCount; ++index) {
    packet(scan, index, 3000 + static_cast<uint32_t>(index) * 2000);
  }
  packet(scan, 0, 183000);
  ASSERT_TRUE(!scan.ready());
  ASSERT_TRUE(scan.droppedScans() == 1);

  // An early angle zero is out of order, not evidence of a new scan.
  scan.reset();
  packet(scan, 0, 1000);
  for (uint8_t index = 1; index <= 20; ++index) {
    packet(scan, index, 1000 + static_cast<uint32_t>(index) * 2000);
  }
  packet(scan, 0, 43000);
  for (uint8_t index = 21; index < RosScan::kPacketCount; ++index) {
    packet(scan, index, 43000 + static_cast<uint32_t>(index - 20) * 2000);
  }
  packet(scan, 0, 181000);
  ASSERT_TRUE(!scan.ready());
  ASSERT_TRUE(scan.droppedScans() == 1);

  // Invalid distances remain zero, never a zero-metre hit.
  scan.reset();
  packet(scan, 0, 0, false);
  scan.point(0.0f, 0.0f, 0.0f);
  scan.point(1.0f, 16384.0f, 1.0f);
  scan.point(2.0f, 102.0f, 1002.0f);
  scan.point(3.0f, 103.0f, 1003.0f);
  for (uint8_t index = 1; index < RosScan::kPacketCount; ++index) {
    packet(scan, index, static_cast<uint32_t>(index) * 2000);
  }
  packet(scan, 0, 181000);
  ASSERT_TRUE(scan.ready());
  ASSERT_TRUE(scan.frame().ranges_mm[0] == 0);
  ASSERT_TRUE(scan.frame().ranges_mm[1] == 0);
  ASSERT_TRUE(scan.frame().valid_points == 358);
  ASSERT_TRUE(scan.frame().invalid_points == 2);
  ASSERT_TRUE(scan.frame().missing_points == 0);

  std::cout << "ROS scan aggregation checks passed.\n";

}

TEST(LidarAggregation, PublishesRevolutionsWhenAngleZeroIsNeverReceived) {
  RosScan scan;
  scan.reset();

  // Overspeed UART loss can repeat the same subset every turn. Only odd
  // indices arrive here, so index 0 is never seen.
  for (uint32_t turn = 0; turn < 4; ++turn) {
    for (uint8_t index = 1; index < RosScan::kPacketCount; index += 2) {
      packet(scan, index, turn * 180000 + static_cast<uint32_t>(index) * 2000);
    }
    if (turn == 0) {
      ASSERT_TRUE(!scan.ready());
      continue;
    }
    ASSERT_TRUE(scan.ready());
    const RosScan::Frame frame = scan.frame();
    EXPECT_EQ(frame.seq, turn);
    EXPECT_EQ(frame.packet_count, 45u);
    EXPECT_EQ(frame.missing_packets, 45u);
    EXPECT_EQ(frame.valid_points, 180u);
    EXPECT_EQ(frame.invalid_points, 0u);
    EXPECT_EQ(frame.missing_points, 180u);
    EXPECT_EQ(frame.ranges_mm[0], 0u);
    EXPECT_EQ(frame.ranges_mm[4], 104u);
    EXPECT_EQ(frame.scan_time_us, 180000u);
    scan.consume();
  }
  EXPECT_EQ(scan.droppedScans(), 0u);
}

TEST(LidarAggregation, LateWrapKeepsFinishedRevolution) {
  RosScan scan;
  scan.reset();

  // Indices 89 and 0..6 are lost: 88 -> 7 is a modulo-90 step of 9, a real
  // wrap. The finished revolution must still publish.
  for (uint8_t index = 0; index <= 88; ++index) {
    packet(scan, index, static_cast<uint32_t>(index) * 2000);
  }
  packet(scan, 7, 194000);
  ASSERT_TRUE(scan.ready());
  const RosScan::Frame done = scan.frame();
  EXPECT_EQ(done.packet_count, 89u);
  EXPECT_EQ(done.missing_packets, 1u);
  EXPECT_EQ(done.valid_points, 356u);
  EXPECT_EQ(done.scan_time_us, 180000u);  // 194 ms over 97 packet periods.
  EXPECT_EQ(done.ranges_mm[359], 0u);
  scan.consume();

  for (uint8_t index = 8; index < RosScan::kPacketCount; ++index) {
    packet(scan, index, 194000 + static_cast<uint32_t>(index - 7) * 2000);
  }
  packet(scan, 0, 360000);
  ASSERT_TRUE(scan.ready());
  const RosScan::Frame next = scan.frame();
  EXPECT_EQ(next.packet_count, 83u);
  EXPECT_EQ(next.missing_packets, 7u);
  EXPECT_EQ(next.valid_points, 332u);
  EXPECT_EQ(next.missing_points, 28u);
  EXPECT_EQ(next.ranges_mm[27], 0u);
  EXPECT_EQ(next.ranges_mm[28], 128u);
  EXPECT_EQ(scan.droppedScans(), 0u);
}
