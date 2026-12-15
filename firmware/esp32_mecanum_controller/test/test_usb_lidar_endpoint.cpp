#include "usb_link/lidar_endpoint.h"

#include <array>
#include <cstdint>

#include <gtest/gtest.h>

namespace {

void put_u64(uint8_t* output, uint64_t value) {
    for (unsigned i = 0; i < 8; ++i)
        output[i] = static_cast<uint8_t>(value >> (8 * i));
}

TEST(UsbLidarRequest, DecodesExactStartAndStopPayloads) {
    std::array<uint8_t, usb_link::kLidarRequestPayloadSize> payload{};
    put_u64(payload.data(), 7);
    usb_link::write_u32(payload.data() + 8, 0x12345678);
    payload[12] = static_cast<uint8_t>(usb_link::LidarAction::Start);
    usb_link::write_u16(payload.data() + 13, 5500);

    usb_link::LidarRequest request{};
    ASSERT_TRUE(usb_link::decode_lidar_request(payload.data(), payload.size(), request));
    EXPECT_EQ(request.request_id, 7u);
    EXPECT_EQ(request.expected_generation, 0x12345678u);
    EXPECT_EQ(request.action, usb_link::LidarAction::Start);
    EXPECT_EQ(request.target_millihz, 5500u);

    payload[12] = static_cast<uint8_t>(usb_link::LidarAction::Stop);
    usb_link::write_u16(payload.data() + 13, 0);
    ASSERT_TRUE(usb_link::decode_lidar_request(payload.data(), payload.size(), request));
    EXPECT_EQ(request.action, usb_link::LidarAction::Stop);
    EXPECT_EQ(request.target_millihz, 0u);
}

TEST(UsbLidarRequest, MapsWireActionToExistingControlQueueCommand) {
    usb_link::LidarRequest request{};
    request.action = usb_link::LidarAction::Start;
    request.target_millihz = 5500;
    auto command = usb_link::lidar_command(request);
    EXPECT_EQ(command.type, bench::CommandType::Start);
    EXPECT_FLOAT_EQ(command.target_hz, 5.5f);

    request.action = usb_link::LidarAction::Stop;
    request.target_millihz = 0;
    command = usb_link::lidar_command(request);
    EXPECT_EQ(command.type, bench::CommandType::Stop);
}

TEST(UsbLidarRequest, RejectsInvalidLengthIdActionAndTarget) {
    std::array<uint8_t, usb_link::kLidarRequestPayloadSize> payload{};
    usb_link::LidarRequest request{};

    put_u64(payload.data(), 1);
    payload[12] = static_cast<uint8_t>(usb_link::LidarAction::Start);
    usb_link::write_u16(payload.data() + 13, 4999);
    EXPECT_FALSE(usb_link::decode_lidar_request(payload.data(), payload.size(), request));
    usb_link::write_u16(payload.data() + 13, 6001);
    EXPECT_FALSE(usb_link::decode_lidar_request(payload.data(), payload.size(), request));
    payload[12] = 3;
    usb_link::write_u16(payload.data() + 13, 5500);
    EXPECT_FALSE(usb_link::decode_lidar_request(payload.data(), payload.size(), request));
    payload[12] = static_cast<uint8_t>(usb_link::LidarAction::Stop);
    usb_link::write_u16(payload.data() + 13, 1);
    EXPECT_FALSE(usb_link::decode_lidar_request(payload.data(), payload.size(), request));
    payload.fill(0);
    payload[12] = static_cast<uint8_t>(usb_link::LidarAction::Stop);
    EXPECT_FALSE(usb_link::decode_lidar_request(payload.data(), payload.size(), request));
    EXPECT_FALSE(usb_link::decode_lidar_request(payload.data(), payload.size() - 1, request));
}

TEST(UsbLidarRequest, RequiresIncreasingIdsWithinTheCurrentEpoch) {
    usb_link::LidarRequestSequence sequence;
    sequence.begin_epoch(11);
    EXPECT_TRUE(sequence.accept(11, 4));
    EXPECT_FALSE(sequence.accept(11, 4));
    EXPECT_FALSE(sequence.accept(11, 3));
    EXPECT_FALSE(sequence.accept(12, 5));
    sequence.begin_epoch(12);
    EXPECT_TRUE(sequence.accept(12, 1));
    EXPECT_FALSE(sequence.accept(0, 2));
}

TEST(UsbLidarRequest, StartRequiresFreshMatchingGenerationButStopDoesNot) {
    usb_link::LidarRequest start{};
    start.request_id = 1;
    start.expected_generation = 7;
    start.action = usb_link::LidarAction::Start;
    start.target_millihz = 5500;
    EXPECT_EQ(usb_link::lidar_request_admission(start, true, 7, 1000, 1100),
              usb_link::LidarReason::None);
    EXPECT_EQ(usb_link::lidar_request_admission(start, true, 8, 1000, 1100),
              usb_link::LidarReason::StaleGeneration);
    EXPECT_EQ(usb_link::lidar_request_admission(start, false, 7, 1000, 1100),
              usb_link::LidarReason::Disconnected);
    EXPECT_EQ(usb_link::lidar_request_admission(start, true, 7, 1000, 260001),
              usb_link::LidarReason::Disconnected);

    start.action = usb_link::LidarAction::Stop;
    start.target_millihz = 0;
    EXPECT_EQ(usb_link::lidar_request_admission(start, false, 0, 0, 1000000),
              usb_link::LidarReason::None);
}

TEST(UsbLidarRequest, QueuedStartMustStillBelongToTheCurrentDriveSession) {
    EXPECT_TRUE(usb_link::lidar_request_session_current(4, 9, true, 4, 9));
    EXPECT_FALSE(usb_link::lidar_request_session_current(4, 9, false, 4, 9));
    EXPECT_FALSE(usb_link::lidar_request_session_current(3, 9, true, 4, 9));
    EXPECT_FALSE(usb_link::lidar_request_session_current(4, 8, true, 4, 9));
    EXPECT_FALSE(usb_link::lidar_request_session_current(4, 0, true, 4, 9));
}

TEST(UsbLidarPayload, EncodesResultAndStatusAtFixedWireOffsets) {
    uint8_t result[usb_link::kLidarResultPayloadSize]{};
    ASSERT_EQ(usb_link::serialize_lidar_result(
                  0x0807060504030201ull, 0x12345678,
                  usb_link::LidarResultPhase::Acknowledged, true,
                  usb_link::LidarReason::StaleGeneration, result), sizeof(result));
    EXPECT_EQ(result[0], 1u);
    EXPECT_EQ(result[7], 8u);
    EXPECT_EQ(usb_link::read_u32(result + 8), 0x12345678u);
    EXPECT_EQ(result[12], 3u);
    EXPECT_EQ(result[13], 0u);
    EXPECT_EQ(usb_link::read_u16(result + 14), 12u);

    usb_link::LidarStatusPayload status{};
    status.request_id = 9;
    status.generation = 10;
    status.owner = 2;
    status.motor_state = 2;
    status.flags = usb_link::kLidarStatusConnected |
                   usb_link::kLidarStatusStreaming |
                   usb_link::kLidarStatusFeedbackFresh;
    status.target_millihz = 5500;
    status.speed_millihz = 5425;
    status.sample_us = 0xA1B2C3D4;
    status.reason = usb_link::LidarReason::None;
    uint8_t encoded[usb_link::kLidarStatusPayloadSize]{};
    ASSERT_EQ(usb_link::serialize_lidar_status(status, encoded), sizeof(encoded));
    EXPECT_EQ(usb_link::read_u32(encoded + 8), 10u);
    EXPECT_EQ(encoded[12], 2u);
    EXPECT_EQ(encoded[13], 2u);
    EXPECT_EQ(usb_link::read_u16(encoded + 14), status.flags);
    EXPECT_EQ(usb_link::read_u16(encoded + 16), 5500u);
    EXPECT_EQ(usb_link::read_u16(encoded + 18), 5425u);
    EXPECT_EQ(usb_link::read_u32(encoded + 20), 0xA1B2C3D4u);
    EXPECT_EQ(usb_link::read_u16(encoded + 24), 0u);
}

TEST(UsbLidarPayload, MapsStableReasonCodesWithoutGuessingUnknownReasons) {
    EXPECT_EQ(static_cast<uint16_t>(usb_link::lidar_reason("stale_generation")), 12u);
    EXPECT_EQ(static_cast<uint16_t>(usb_link::lidar_reason("pwm_feedback_fault")), 11u);
    EXPECT_EQ(static_cast<uint16_t>(usb_link::lidar_reason("motor_power_unverified")), 4u);
    EXPECT_EQ(static_cast<uint16_t>(usb_link::lidar_reason("host_stop")), 0u);
    EXPECT_EQ(static_cast<uint16_t>(usb_link::lidar_reason("unrecognized")), 0u);
}

}  // namespace
