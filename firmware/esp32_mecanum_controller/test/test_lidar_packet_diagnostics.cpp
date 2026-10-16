#include <gtest/gtest.h>
#include <cstdint>
#include "lidar/packet_diagnostics.h"
#include "lidar/ros_scan.h"

namespace {
void packet(uint8_t* out, uint8_t index) {
    for (size_t i = 0; i < 22; ++i) out[i] = 0;
    out[0] = 0xfa;
    out[1] = static_cast<uint8_t>(0xa0 + index);
    for (size_t quad = 0; quad < 4; ++quad) {
        out[4 + quad * 4] = 0xe8; // 1000 mm, little-endian.
        out[5 + quad * 4] = 0x03;
    }
}
}

TEST(LidarPacketDiagnostics, SeparatesRawFlagsAndCountsZeroDistance) {
    uint8_t bytes[22]{};
    packet(bytes, 0);
    bytes[4] = 0; bytes[5] = 0x80;  // invalid flag, zero range
    bytes[8] = 10; bytes[9] = 0x40; // strength warning, nonzero range
    bytes[12] = 3; bytes[13] = 0xc0; // both flags
    bytes[16] = 4; bytes[17] = 0x01;

    lidar::PacketDiagnostics diagnostics;
    diagnostics.observe_checksum_valid(bytes, sizeof(bytes));
    EXPECT_EQ(diagnostics.invalid_data_readings, 2u);
    EXPECT_EQ(diagnostics.strength_warnings, 2u);
    EXPECT_EQ(diagnostics.zero_distances, 1u);
    EXPECT_EQ(diagnostics.index_transitions, 0u); // first valid index is a baseline
    EXPECT_EQ(diagnostics.usable_readings, 1u);
}

TEST(LidarPacketDiagnostics, CountsValidIndexTransitionsDuplicatesAndBackwards) {
    uint8_t bytes[22]{};
    lidar::PacketDiagnostics diagnostics;
    for (uint8_t index : {0, 0, 1, 89, 0, 88, 87}) {
        packet(bytes, index);
        diagnostics.observe_checksum_valid(bytes, sizeof(bytes));
    }
    EXPECT_EQ(diagnostics.index_transitions, 5u);
    EXPECT_EQ(diagnostics.duplicate_indices, 1u);
    EXPECT_EQ(diagnostics.backward_indices, 1u); // only 88->87; 89->0 is a wrap

    packet(bytes, 88);
    diagnostics.observe_checksum_valid(bytes, sizeof(bytes));
    EXPECT_EQ(diagnostics.backward_indices, 1u); // 87->88 is forward
    packet(bytes, 20);
    diagnostics.observe_checksum_valid(bytes, sizeof(bytes));
    EXPECT_EQ(diagnostics.backward_indices, 2u); // 88->20 is reverse outside boundary

    bytes[1] = 0x9f; // checksum-valid callback with an invalid index byte
    diagnostics.observe_checksum_valid(bytes, sizeof(bytes));
    EXPECT_EQ(diagnostics.invalid_indices, 1u);
    packet(bytes, 89); // baseline is re-established after invalid input
    diagnostics.observe_checksum_valid(bytes, sizeof(bytes));
    EXPECT_EQ(diagnostics.backward_indices, 2u);
}

TEST(LidarPacketDiagnostics, MalformedCallbackIsBoundedAndResetsIndexBaseline) {
    uint8_t bytes[22]{};
    packet(bytes, 4);
    lidar::PacketDiagnostics diagnostics;
    diagnostics.observe_checksum_valid(bytes, sizeof(bytes));
    diagnostics.observe_checksum_valid(bytes, sizeof(bytes) - 1);
    EXPECT_EQ(diagnostics.invalid_indices, 1u);
    packet(bytes, 3);
    diagnostics.observe_checksum_valid(bytes, sizeof(bytes));
    EXPECT_EQ(diagnostics.index_transitions, 0u);
    diagnostics.observe_checksum_valid(nullptr, sizeof(bytes));
    EXPECT_EQ(diagnostics.invalid_indices, 2u);
}

TEST(LidarPacketGate, InvalidIndexRejectsFourPointsAndLeavesGapUnknown) {
    RosScan scan;
    lidar::PacketDiagnostics diagnostics;
    lidar::PacketCallbackGate gate;
    uint8_t bytes[22]{};
    uint32_t timestamp = 1000;

    const auto emit = [&](uint8_t index, bool valid_header = true) {
        packet(bytes, index);
        if (!valid_header) {
            bytes[0] = 0xfa;
            bytes[1] = 0xfa; // Out of range but CRC-valid callback.
            bytes[5] = 0x83; // Must not be counted as a measurement flag.
        }
        const bool valid = diagnostics.observe_checksum_valid(bytes, sizeof(bytes));
        gate.begin_packet(valid);
        if (valid) scan.packet(static_cast<uint8_t>(bytes[1] - 0xa0), timestamp);
        for (uint8_t quad = 0; quad < 4; ++quad) {
            const uint16_t raw_angle = static_cast<uint16_t>(index * 4 + quad);
            if (gate.allow_points())
                scan.point(static_cast<float>(raw_angle), 1000.0f + raw_angle, 100.0f);
        }
        timestamp += 1000;
    };

    emit(0);
    emit(1);
    emit(90, false); // The four following vendor point callbacks are all suppressed.
    emit(3);         // Scanner sees a gap from 1 to 3 and leaves index 2 unknown.
    for (uint8_t index = 4; index < RosScan::kPacketCount; ++index) emit(index);
    emit(0);         // Valid boundary closes the prior, partial revolution.

    ASSERT_TRUE(scan.ready());
    const RosScan::Frame frame = scan.frame();
    EXPECT_EQ(frame.packet_count, 89u);
    EXPECT_EQ(frame.missing_packets, 1u);
    EXPECT_EQ(frame.valid_points, 356u);
    EXPECT_EQ(frame.invalid_points, 0u);
    EXPECT_EQ(frame.ranges_mm[8], 0u);
    EXPECT_EQ(frame.ranges_mm[11], 0u);
    EXPECT_EQ(frame.ranges_mm[360 - 1], 1359u);
    EXPECT_EQ(diagnostics.invalid_indices, 1u);
    EXPECT_EQ(diagnostics.invalid_data_readings, 0u);
    EXPECT_EQ(diagnostics.usable_readings, 360u); // Includes boundary packet's next-frame readings.
}
