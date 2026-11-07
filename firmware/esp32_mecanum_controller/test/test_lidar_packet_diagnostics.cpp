#include <gtest/gtest.h>
#include <cstdint>
#include "lidar/packet_diagnostics.h"
#include "lidar/ros_scan.h"

namespace {
void packet(uint8_t* out, uint8_t index) {
    for (size_t i = 0; i < 22; ++i) out[i] = 0;
    out[0] = 0xfa;
    out[1] = static_cast<uint8_t>(0xa0 + index);
    out[2] = 0x00; // 5 Hz: raw speed is RPM/64 = 19,200.
    out[3] = 0x4b;
    for (size_t quad = 0; quad < 4; ++quad) {
        out[4 + quad * 4] = 0xe8; // 1000 mm, little-endian.
        out[5 + quad * 4] = 0x03;
    }
}
}

TEST(LidarPacketDiagnostics, ZeroSpeedDoesNotAdvanceSequenceOrBecomeMeasurement) {
    uint8_t bytes[22]{};
    lidar::PacketDiagnostics diagnostics;

    packet(bytes, 0);
    ASSERT_TRUE(diagnostics.observe_checksum_valid(bytes, sizeof(bytes)));

    packet(bytes, 1);
    bytes[2] = 0;
    bytes[3] = 0;
    EXPECT_FALSE(diagnostics.observe_checksum_valid(bytes, sizeof(bytes)));
    EXPECT_EQ(diagnostics.zero_speed_packets, 1u);
    EXPECT_EQ(diagnostics.index_transitions, 0u);

    packet(bytes, 1); // The zero-speed packet did not consume index 1.
    EXPECT_TRUE(diagnostics.observe_checksum_valid(bytes, sizeof(bytes)));
    EXPECT_EQ(diagnostics.zero_speed_packets, 1u);
    EXPECT_EQ(diagnostics.index_transitions, 1u);
    EXPECT_EQ(diagnostics.usable_readings, 12u); // Raw CRC-valid readings remain diagnostic.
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
    const uint8_t indices[] = {86, 89, 0, 4, 4, 3, 5};
    const bool expected[] = {true, true, true, true, false, false, true};
    for (size_t i = 0; i < sizeof(indices) / sizeof(indices[0]); ++i) {
        packet(bytes, indices[i]);
        EXPECT_EQ(diagnostics.observe_checksum_valid(bytes, sizeof(bytes)), expected[i]);
    }
    EXPECT_EQ(diagnostics.index_transitions, 5u);
    EXPECT_EQ(diagnostics.duplicate_indices, 1u);
    EXPECT_EQ(diagnostics.backward_indices, 1u); // 4->3; 89->0 is a forward wrap.

    packet(bytes, 6);
    EXPECT_TRUE(diagnostics.observe_checksum_valid(bytes, sizeof(bytes)));
    packet(bytes, 50); // A 44-index forward gap is accepted.
    EXPECT_TRUE(diagnostics.observe_checksum_valid(bytes, sizeof(bytes)));
    packet(bytes, 51);
    EXPECT_TRUE(diagnostics.observe_checksum_valid(bytes, sizeof(bytes)));
    packet(bytes, 6); // Delta 45 is ambiguous and rejected without moving baseline 51.
    EXPECT_FALSE(diagnostics.observe_checksum_valid(bytes, sizeof(bytes)));
    EXPECT_EQ(diagnostics.backward_indices, 2u);

    bytes[1] = 0x9f; // checksum-valid callback with an invalid index byte
    EXPECT_FALSE(diagnostics.observe_checksum_valid(bytes, sizeof(bytes)));
    EXPECT_EQ(diagnostics.invalid_indices, 1u);
    packet(bytes, 89); // Valid forward progress is still measured from accepted index 51.
    EXPECT_TRUE(diagnostics.observe_checksum_valid(bytes, sizeof(bytes)));
    EXPECT_EQ(diagnostics.backward_indices, 2u);
}

TEST(LidarPacketDiagnostics, AcceptsLostStartOfRevolutionAcrossIndexZero) {
    uint8_t bytes[22]{};
    lidar::PacketDiagnostics diagnostics;
    packet(bytes, 89);
    EXPECT_TRUE(diagnostics.observe_checksum_valid(bytes, sizeof(bytes)));
    packet(bytes, 5); // 89->5 is a six-packet forward wrap after lost indices 0..4.
    EXPECT_TRUE(diagnostics.observe_checksum_valid(bytes, sizeof(bytes)));
    EXPECT_EQ(diagnostics.backward_indices, 0u);
}

TEST(LidarPacketDiagnostics, AcceptsForwardGap44AndRejectsAmbiguousHalfTurn) {
    uint8_t bytes[22]{};
    lidar::PacketDiagnostics diagnostics;
    packet(bytes, 0);
    EXPECT_TRUE(diagnostics.observe_checksum_valid(bytes, sizeof(bytes)));
    packet(bytes, 45); // Exact half-turn cannot be distinguished from backwards progress.
    EXPECT_FALSE(diagnostics.observe_checksum_valid(bytes, sizeof(bytes)));
    packet(bytes, 44);
    EXPECT_TRUE(diagnostics.observe_checksum_valid(bytes, sizeof(bytes)));
    EXPECT_EQ(diagnostics.backward_indices, 1u);
    EXPECT_EQ(diagnostics.index_transitions, 2u);
}

TEST(LidarPacketDiagnostics, RejectsDuplicateAndBackwardWithoutMovingAcceptedBaseline) {
    uint8_t bytes[22]{};
    lidar::PacketDiagnostics diagnostics;

    packet(bytes, 0);
    EXPECT_TRUE(diagnostics.observe_checksum_valid(bytes, sizeof(bytes)));
    packet(bytes, 2); // Forward gaps remain valid.
    EXPECT_TRUE(diagnostics.observe_checksum_valid(bytes, sizeof(bytes)));
    packet(bytes, 2);
    EXPECT_FALSE(diagnostics.observe_checksum_valid(bytes, sizeof(bytes)));
    packet(bytes, 1); // Backwards is rejected and does not replace accepted index 2.
    EXPECT_FALSE(diagnostics.observe_checksum_valid(bytes, sizeof(bytes)));
    packet(bytes, 3);
    EXPECT_TRUE(diagnostics.observe_checksum_valid(bytes, sizeof(bytes)));

    EXPECT_EQ(diagnostics.duplicate_indices, 1u);
    EXPECT_EQ(diagnostics.backward_indices, 1u);
    EXPECT_EQ(diagnostics.index_transitions, 3u);
    EXPECT_EQ(diagnostics.usable_readings, 20u); // Preserve CRC/index-range raw diagnostics.
}

TEST(LidarPacketDiagnostics, MalformedCallbackKeepsAcceptedIndexBaseline) {
    uint8_t bytes[22]{};
    packet(bytes, 4);
    lidar::PacketDiagnostics diagnostics;
    diagnostics.observe_checksum_valid(bytes, sizeof(bytes));
    diagnostics.observe_checksum_valid(bytes, sizeof(bytes) - 1);
    EXPECT_EQ(diagnostics.invalid_indices, 1u);
    packet(bytes, 3);
    EXPECT_FALSE(diagnostics.observe_checksum_valid(bytes, sizeof(bytes)));
    EXPECT_EQ(diagnostics.index_transitions, 1u);
    EXPECT_EQ(diagnostics.backward_indices, 1u);
    diagnostics.observe_checksum_valid(nullptr, sizeof(bytes));
    EXPECT_EQ(diagnostics.invalid_indices, 2u);
    packet(bytes, 5);
    EXPECT_TRUE(diagnostics.observe_checksum_valid(bytes, sizeof(bytes)));
    EXPECT_EQ(diagnostics.index_transitions, 2u);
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
