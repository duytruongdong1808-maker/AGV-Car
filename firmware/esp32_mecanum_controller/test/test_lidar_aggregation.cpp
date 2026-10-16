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

  // Wait for an explicit angle-zero packet; do not publish startup fragments.
  packet(scan, 12, 1000);
  ASSERT_TRUE(!scan.ready());
  revolution(scan, 10000);
  packet(scan, 0, 200000);
  ASSERT_TRUE(scan.ready());
  const RosScan::Frame first = scan.frame();
  ASSERT_TRUE(first.seq == 1);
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
  ASSERT_TRUE(partial.seq == 2);
  ASSERT_TRUE(partial.packet_count == 89 && partial.missing_packets == 1);
  ASSERT_TRUE(partial.valid_points == 356);
  ASSERT_TRUE(partial.invalid_points == 0 && partial.missing_points == 4);
  ASSERT_TRUE(partial.ranges_mm[200] == 0);
  ASSERT_TRUE(partial.ranges_mm[203] == 0);
  scan.consume();

  // Losing angle zero at wrap closes the prior scan, then quarantines the
  // next partial revolution until a later explicit zero. No cross-scan mix.
  remainder(scan, 390000);
  packet(scan, 1, 580000);
  ASSERT_TRUE(scan.ready());
  ASSERT_TRUE(scan.frame().seq == 3);
  ASSERT_TRUE(scan.frame().valid_points == 360);
  scan.consume();
  for (uint8_t index = 2; index < RosScan::kPacketCount; ++index) {
    packet(scan, index, 582000 + static_cast<uint32_t>(index - 2) * 2000);
  }
  packet(scan, 0, 760000);
  ASSERT_TRUE(!scan.ready());  // The angle-zero-missing fragment was dropped.
  ASSERT_TRUE(scan.droppedScans() == 1);
  remainder(scan, 760000);
  packet(scan, 0, 940000);
  ASSERT_TRUE(scan.ready());
  ASSERT_TRUE(scan.frame().seq == 5);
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
  packet(scan, 39, 361000);  // Out-of-order, not a plausible wrap.
  for (uint8_t index = 40; index < RosScan::kPacketCount; ++index) {
    packet(scan, index, 361000 + static_cast<uint32_t>(index - 39) * 2000);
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
