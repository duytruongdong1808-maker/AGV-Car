#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <cstring>
#include <deque>
#include <limits>
#include <new>
#include <vector>

#include "LDS_LDS02RR.h"
#include "PID_v1_0_0.h"

namespace {
unsigned long fake_millis = 0;
std::deque<int> input_bytes;

class InspectableLds02rr : public LDS_LDS02RR {
public:
    float rpm() const { return scan_rpm; }
    float pwm() const { return pwm_val; }
    float last_pwm() const { return pwm_last; }
    float duty_limit() const { return motor_duty_limit_; }
    bool speed_pending() const { return speed_sample_pending; }
};

std::vector<float> motor_outputs;
std::vector<float> point_angles;
uint32_t packet_callbacks = 0;
uint32_t invalid_packet_errors = 0;
uint32_t checksum_errors = 0;

int read_byte() {
    if (input_bytes.empty()) return -1;
    const int value = input_bytes.front();
    input_bytes.pop_front();
    return value;
}

void motor(float value, LDS::lds_pin_t pin) {
    if (pin == LDS::LDS_MOTOR_PWM_PIN && value >= 0.0f)
        motor_outputs.push_back(value);
}

void packet(uint8_t*, uint16_t, bool) { ++packet_callbacks; }
void point(float angle, float, float, bool) { point_angles.push_back(angle); }
void error(LDS::result_t code, String) {
    if (code == LDS::ERROR_INVALID_PACKET) ++invalid_packet_errors;
    if (code == LDS::ERROR_CHECKSUM) ++checksum_errors;
}

std::array<uint8_t, 22> make_packet(uint8_t index, float scan_hz) {
    std::array<uint8_t, 22> bytes{};
    bytes[0] = 0xfa;
    bytes[1] = index;
    const uint16_t speed = static_cast<uint16_t>(scan_hz * 60.0f * 64.0f + 0.5f);
    bytes[2] = static_cast<uint8_t>(speed & 0xff);
    bytes[3] = static_cast<uint8_t>(speed >> 8);
    for (size_t quad = 0; quad < 4; ++quad) {
        const size_t offset = 4 + quad * 4;
        bytes[offset] = 0xe8;
        bytes[offset + 1] = 0x03;
        bytes[offset + 2] = 0x20;
    }

    uint32_t checksum_input = 0;
    for (size_t offset = 0; offset < 20; offset += 2) {
        const uint16_t word = static_cast<uint16_t>(bytes[offset]) |
            (static_cast<uint16_t>(bytes[offset + 1]) << 8);
        checksum_input = (checksum_input << 1) + word;
    }
    uint32_t checksum = (checksum_input & 0x7fff) + (checksum_input >> 15);
    checksum &= 0x7fff;
    bytes[20] = static_cast<uint8_t>(checksum & 0xff);
    bytes[21] = static_cast<uint8_t>(checksum >> 8);
    return bytes;
}

void append(const std::array<uint8_t, 22>& bytes) {
    for (uint8_t value : bytes) input_bytes.push_back(value);
}

class Lds02rrDriverTest : public testing::Test {
protected:
    void SetUp() override {
        fake_millis = 1000;
        input_bytes.clear();
        motor_outputs.clear();
        point_angles.clear();
        packet_callbacks = invalid_packet_errors = checksum_errors = 0;
        decoder_.setSerialReadCallback(read_byte);
        decoder_.setMotorPinCallback(motor);
        decoder_.setPacketCallback(packet);
        decoder_.setScanPointCallback(point);
        decoder_.setErrorCallback(error);
        decoder_.init();
        decoder_.setScanTargetFreqHz(5.0f);
        ASSERT_EQ(decoder_.start(), LDS::RESULT_OK);
    }

    void TearDown() override {
        decoder_.stop();
    }

    void feed(const std::vector<uint8_t>& bytes) {
        for (uint8_t value : bytes) input_bytes.push_back(value);
        decoder_.loop();
    }

    void feed(const std::array<uint8_t, 22>& bytes) {
        append(bytes);
        decoder_.loop();
    }

    InspectableLds02rr decoder_;
};
} // namespace

unsigned long millis() { return fake_millis; }

TEST_F(Lds02rrDriverTest, InvalidIndexCannotChangePidFeedbackOrEmitPoints) {
    feed(make_packet(0xa0, 5.0f));
    ASSERT_EQ(point_angles.size(), 4u);
    ASSERT_NEAR(decoder_.rpm(), 300.0f, 0.001f);
    ASSERT_NEAR(decoder_.pwm(), 0.5f, 0.001f);
    ASSERT_FALSE(motor_outputs.empty());
    ASSERT_NEAR(motor_outputs.back(), 0.5f, 0.001f);
    const size_t motor_writes_after_valid_packet = motor_outputs.size();
    const float duty_after_valid_packet = decoder_.pwm();

    fake_millis += 20;
    feed(make_packet(0x9f, 12.5f));

    EXPECT_NEAR(decoder_.rpm(), 300.0f, 0.001f);
    EXPECT_NEAR(decoder_.pwm(), duty_after_valid_packet, 0.001f);
    EXPECT_EQ(motor_outputs.size(), motor_writes_after_valid_packet);
    EXPECT_NEAR(motor_outputs.back(), 0.5f, 0.001f);
    EXPECT_EQ(point_angles.size(), 4u);
    EXPECT_EQ(packet_callbacks, 2u); // CRC-valid invalid index remains diagnosable.
    EXPECT_EQ(invalid_packet_errors, 1u);
    EXPECT_EQ(checksum_errors, 0u);
}

TEST_F(Lds02rrDriverTest, ZeroRpmAtStartupCannotRaiseStartupDuty) {
    feed(make_packet(0xa0, 0.0f)); // CRC-valid, but no rotation feedback.

    EXPECT_NEAR(decoder_.rpm(), 0.0f, 0.001f);
    EXPECT_FLOAT_EQ(decoder_.pwm(), 0.5f);
    EXPECT_FLOAT_EQ(decoder_.last_pwm(), 0.5f);
    EXPECT_FALSE(decoder_.speed_pending());
    EXPECT_TRUE(point_angles.empty());
    EXPECT_EQ(packet_callbacks, 1u); // Keep raw CRC-valid diagnostics.
    EXPECT_EQ(invalid_packet_errors, 1u);
    EXPECT_EQ(checksum_errors, 0u);

    feed(make_packet(0xa0, 5.0f)); // The zero-speed first packet did not seed the index.
    EXPECT_NEAR(decoder_.rpm(), 300.0f, 0.001f);
    EXPECT_EQ(point_angles.size(), 4u);
    EXPECT_FALSE(decoder_.speed_pending());
}

TEST_F(Lds02rrDriverTest, ForwardZeroRpmPacketsDoNotChangePidOrConsumeIndices) {
    feed(make_packet(0xa0, 5.0f));
    ASSERT_EQ(point_angles.size(), 4u);
    const float accepted_rpm = decoder_.rpm();
    const float accepted_pwm = decoder_.pwm();

    fake_millis += 20;
    feed(make_packet(0xa1, 0.0f));
    feed(make_packet(0xa2, 0.0f));
    EXPECT_NEAR(decoder_.rpm(), accepted_rpm, 0.001f);
    EXPECT_FLOAT_EQ(decoder_.pwm(), accepted_pwm);
    EXPECT_EQ(point_angles.size(), 4u);
    EXPECT_FALSE(decoder_.speed_pending());
    EXPECT_EQ(packet_callbacks, 3u);
    EXPECT_EQ(invalid_packet_errors, 2u);
    EXPECT_EQ(checksum_errors, 0u);

    feed(make_packet(0xa1, 4.0f)); // Forward from A0; skipped zero-speed A1/A2 did not move baseline.
    EXPECT_NEAR(decoder_.rpm(), 240.0f, 0.001f);
    EXPECT_EQ(point_angles.size(), 8u);
    EXPECT_GT(decoder_.pwm(), accepted_pwm);
}

TEST_F(Lds02rrDriverTest, PositiveHighSpeedFeedbackStillReducesPidDuty) {
    feed(make_packet(0xa0, 5.0f));
    ASSERT_FLOAT_EQ(decoder_.pwm(), 0.5f);

    fake_millis += 20;
    feed(make_packet(0xa1, 7.0f)); // Above the runtime overspeed guard, but still valid PID feedback.
    EXPECT_NEAR(decoder_.rpm(), 420.0f, 0.001f);
    EXPECT_LT(decoder_.pwm(), 0.5f);
    EXPECT_EQ(point_angles.size(), 8u);
    EXPECT_EQ(invalid_packet_errors, 0u);
}

TEST_F(Lds02rrDriverTest, ChecksumFailureDoesNotChangeSpeedOrEmitPoints) {
    feed(make_packet(0xa0, 5.0f));
    fake_millis += 20;
    auto corrupted = make_packet(0xa1, 12.5f);
    corrupted[21] ^= 1;
    feed(corrupted);

    EXPECT_NEAR(decoder_.rpm(), 300.0f, 0.001f);
    EXPECT_EQ(point_angles.size(), 4u);
    EXPECT_EQ(packet_callbacks, 1u);
    EXPECT_EQ(invalid_packet_errors, 0u);
    EXPECT_EQ(checksum_errors, 1u);
}

TEST_F(Lds02rrDriverTest, EmbeddedFaInsideValidPayloadDoesNotBreakPacket) {
    auto bytes = make_packet(0xa0, 5.0f);
    bytes[8] = 0xfa;
    // Recompute the CRC after placing the header byte in the payload.
    uint32_t checksum_input = 0;
    for (size_t offset = 0; offset < 20; offset += 2) {
        const uint16_t word = static_cast<uint16_t>(bytes[offset]) |
            (static_cast<uint16_t>(bytes[offset + 1]) << 8);
        checksum_input = (checksum_input << 1) + word;
    }
    const uint32_t checksum = ((checksum_input & 0x7fff) +
                               (checksum_input >> 15)) & 0x7fff;
    bytes[20] = static_cast<uint8_t>(checksum & 0xff);
    bytes[21] = static_cast<uint8_t>(checksum >> 8);
    feed(bytes);

    EXPECT_EQ(packet_callbacks, 1u);
    EXPECT_EQ(point_angles.size(), 4u);
    EXPECT_EQ(checksum_errors, 0u);
}

TEST_F(Lds02rrDriverTest, InsertedByteDroppedByteAndEmbeddedNoiseResynchronize) {
    auto first = make_packet(0xa0, 5.0f);
    auto second = make_packet(0xa1, 5.0f);

    std::vector<uint8_t> inserted(first.begin(), first.end());
    inserted.insert(inserted.begin() + 10, 0x31);
    inserted.insert(inserted.end(), second.begin(), second.end());
    feed(inserted);
    EXPECT_EQ(packet_callbacks, 1u);
    EXPECT_EQ(point_angles.size(), 4u);

    input_bytes.clear(); point_angles.clear(); packet_callbacks = 0; checksum_errors = 0;
    std::vector<uint8_t> dropped(first.begin(), first.end());
    dropped.erase(dropped.begin() + 10);
    const auto after_drop = make_packet(0xa2, 5.0f);
    dropped.insert(dropped.end(), after_drop.begin(), after_drop.end());
    feed(dropped);
    EXPECT_EQ(packet_callbacks, 1u);
    EXPECT_EQ(point_angles.size(), 4u);

    input_bytes.clear(); point_angles.clear(); packet_callbacks = 0; checksum_errors = 0;
    std::vector<uint8_t> noisy{0x31, 0xfa, 0xfa, 0x55, 0x13, 0xfa, 0x42};
    const auto after_noise = make_packet(0xa3, 5.0f);
    noisy.insert(noisy.end(), after_noise.begin(), after_noise.end());
    feed(noisy);
    EXPECT_EQ(packet_callbacks, 1u);
    EXPECT_EQ(point_angles.size(), 4u);
}

TEST_F(Lds02rrDriverTest, StartClearsStaleSpeedAndPartialPacketState) {
    feed(make_packet(0xa0, 5.0f));
    ASSERT_NEAR(decoder_.rpm(), 300.0f, 0.001f);
    feed(std::vector<uint8_t>{0xfa, 0xa1, 0x00});
    ASSERT_EQ(decoder_.stop(), LDS::RESULT_OK);
    ASSERT_EQ(decoder_.start(), LDS::RESULT_OK);

    EXPECT_FLOAT_EQ(decoder_.rpm(), 0.0f);
    EXPECT_FLOAT_EQ(decoder_.pwm(), 0.5f);
    EXPECT_FLOAT_EQ(decoder_.last_pwm(), 0.5f);
    feed(make_packet(0xa0, 4.0f));
    EXPECT_NEAR(decoder_.rpm(), 240.0f, 0.001f);
    EXPECT_EQ(point_angles.size(), 8u);
}

TEST(Lds02rrPid, ConstructorInitializesModeLimitsAndPointersBeforeCalls) {
    alignas(PID_v1) unsigned char storage[sizeof(PID_v1)];
    std::memset(storage, 0xff, sizeof(storage));
    PID_v1* controller = ::new (static_cast<void*>(storage)) PID_v1();

    EXPECT_EQ(controller->GetMode(), 0);
    EXPECT_EQ(controller->GetDirection(), 0);
    controller->SetOutputLimits(0.0f, 1.0f); // Safe before init binds pointers.

    controller->~PID_v1();
}

TEST_F(Lds02rrDriverTest, NoFeedbackStartupHoldsTheBoundedHalfDutyCommand) {
    EXPECT_FLOAT_EQ(decoder_.duty_limit(), 1.0f);
    EXPECT_FLOAT_EQ(decoder_.pwm(), 0.5f);
    EXPECT_FLOAT_EQ(decoder_.last_pwm(), 0.5f);
    ASSERT_FALSE(motor_outputs.empty());
    EXPECT_NEAR(motor_outputs.back(), 0.5f, 0.001f);

    for (uint32_t now = 1020; now <= 2000; now += 20) {
        fake_millis = now;
        decoder_.loop();
        EXPECT_FLOAT_EQ(decoder_.pwm(), 0.5f);
        EXPECT_NEAR(motor_outputs.back(), 0.5f, 0.001f);
    }
}

TEST_F(Lds02rrDriverTest, SoftStartRampsToCeilingAndReseedsAtFirstFeedback) {
    decoder_.stop();
    ASSERT_EQ(decoder_.setMotorDutyLimit(0.8f), LDS::RESULT_OK);
    ASSERT_EQ(decoder_.setMotorStartupDuty(0.5f), LDS::RESULT_OK);
    ASSERT_EQ(decoder_.setMotorStartupRamp(1000), LDS::RESULT_OK);
    decoder_.init();
    decoder_.start();
    EXPECT_FLOAT_EQ(decoder_.pwm(), 0.5f);
    fake_millis = 1500;
    decoder_.loop();
    EXPECT_NEAR(decoder_.pwm(), 0.65f, 0.0001f);
    feed(make_packet(0xa0, 0.0f));
    EXPECT_NEAR(decoder_.pwm(), 0.65f, 0.0001f);
    fake_millis = 2000;
    decoder_.loop();
    EXPECT_FLOAT_EQ(decoder_.pwm(), 0.8f);
    fake_millis = 3000;
    decoder_.loop();
    EXPECT_FLOAT_EQ(decoder_.pwm(), 0.8f);
    feed(make_packet(0xa0, 5.0f));
    EXPECT_FLOAT_EQ(decoder_.pwm(), 0.5f);
    fake_millis += 20;
    feed(make_packet(0xa1, 6.0f));
    EXPECT_NEAR(decoder_.pwm(), 0.3188f, 0.0001f);
    fake_millis += 200;
    decoder_.loop();
    EXPECT_NEAR(decoder_.pwm(), 0.3188f, 0.0001f);
    decoder_.stop();
    decoder_.start();
    EXPECT_FLOAT_EQ(decoder_.pwm(), 0.5f);
}

TEST_F(Lds02rrDriverTest, SoftStartWrapAndValidation) {
    EXPECT_EQ(decoder_.setMotorStartupRamp(1000), LDS::ERROR_NOT_READY);
    decoder_.stop();
    EXPECT_EQ(decoder_.setMotorStartupRamp(5001), LDS::ERROR_INVALID_VALUE);
    ASSERT_EQ(decoder_.setMotorDutyLimit(0.8f), LDS::RESULT_OK);
    ASSERT_EQ(decoder_.setMotorStartupRamp(1000), LDS::RESULT_OK);
    fake_millis = 0xffffff00UL;
    decoder_.init();
    decoder_.start();
    fake_millis = 244;
    decoder_.loop();
    EXPECT_NEAR(decoder_.pwm(), 0.65f, 0.0001f);
    decoder_.stop();
    decoder_.loop();
    EXPECT_FALSE(decoder_.isActive());
}

TEST_F(Lds02rrDriverTest, SaturatedUnderspeedCannotWindUpIntegral) {
    decoder_.stop();
    decoder_.setMotorDutyLimit(0.8f);
    decoder_.init();
    decoder_.start();
    for (unsigned i = 0; i < 100; ++i) {
        fake_millis += 20;
        feed(make_packet(0xa0 + i % 90, 1.0f));
        EXPECT_FLOAT_EQ(decoder_.pwm(), 0.8f);
    }
    fake_millis += 20;
    feed(make_packet(0xa0 + 100 % 90, 6.0f));
    EXPECT_NEAR(decoder_.pwm(), 0.3188f, 0.0001f);
}

TEST_F(Lds02rrDriverTest, StartupDutyIsHeldUntilFeedbackThenPidTakesOver) {
    ASSERT_EQ(decoder_.stop(), LDS::RESULT_OK);
    ASSERT_EQ(decoder_.setMotorStartupDuty(1.0f), LDS::RESULT_OK);
    decoder_.init();
    ASSERT_EQ(decoder_.start(), LDS::RESULT_OK);
    EXPECT_FLOAT_EQ(decoder_.pwm(), 1.0f);
    EXPECT_NEAR(motor_outputs.back(), 1.0f, 0.001f);

    // A stalled motor sends no speed packets; the full kick must persist.
    for (uint32_t now = 1020; now <= 2000; now += 20) {
        fake_millis = now;
        decoder_.loop();
        EXPECT_FLOAT_EQ(decoder_.pwm(), 1.0f);
    }

    fake_millis += 20;
    feed(make_packet(0xa0, 7.0f));  // Spun up past the target: PID reduces duty.
    EXPECT_LT(decoder_.pwm(), 1.0f);
}

TEST_F(Lds02rrDriverTest, StartupDutyIsCappedByLimitAndValidated) {
    ASSERT_EQ(decoder_.stop(), LDS::RESULT_OK);
    for (float invalid : {0.0f, -0.1f, 1.01f, std::numeric_limits<float>::quiet_NaN()})
        EXPECT_EQ(decoder_.setMotorStartupDuty(invalid), LDS::ERROR_INVALID_VALUE);
    ASSERT_EQ(decoder_.setMotorStartupDuty(1.0f), LDS::RESULT_OK);
    ASSERT_EQ(decoder_.setMotorDutyLimit(0.3f), LDS::RESULT_OK);
    decoder_.init();
    ASSERT_EQ(decoder_.start(), LDS::RESULT_OK);
    EXPECT_FLOAT_EQ(decoder_.pwm(), 0.3f);
    EXPECT_EQ(decoder_.setMotorStartupDuty(0.8f), LDS::ERROR_NOT_READY);
}

TEST_F(Lds02rrDriverTest, ConfiguredDutyLimitConstrainsStartupAndPidReversal) {
    ASSERT_EQ(decoder_.stop(), LDS::RESULT_OK);
    ASSERT_EQ(decoder_.setMotorDutyLimit(0.3f), LDS::RESULT_OK);
    decoder_.init();
    ASSERT_EQ(decoder_.start(), LDS::RESULT_OK);

    EXPECT_FLOAT_EQ(decoder_.duty_limit(), 0.3f);
    EXPECT_FLOAT_EQ(decoder_.pwm(), 0.3f);
    EXPECT_FLOAT_EQ(decoder_.last_pwm(), 0.3f);

    feed(make_packet(0xa0, 4.0f));
    ASSERT_FLOAT_EQ(decoder_.pwm(), 0.3f); // Underspeed saturates at the configured ceiling.
    EXPECT_FLOAT_EQ(decoder_.last_pwm(), 0.3f);

    fake_millis += 20;
    feed(make_packet(0xa1, 5.1f));
    EXPECT_GT(decoder_.pwm(), 0.0f);
    EXPECT_LT(decoder_.pwm(), 0.3f); // Reversal is not hidden by runtime-only clamping.
    EXPECT_FLOAT_EQ(decoder_.last_pwm(), decoder_.pwm());
}

TEST_F(Lds02rrDriverTest, DutyLimitValidationAndLifecyclePreserveConfiguration) {
    ASSERT_EQ(decoder_.stop(), LDS::RESULT_OK);
    ASSERT_EQ(decoder_.setMotorDutyLimit(0.3f), LDS::RESULT_OK);
    const float invalid_limits[] = {
        0.0f, -0.1f, 1.01f,
        std::numeric_limits<float>::infinity(),
        -std::numeric_limits<float>::infinity(),
        std::numeric_limits<float>::quiet_NaN(),
    };
    for (float invalid : invalid_limits) {
        EXPECT_EQ(decoder_.setMotorDutyLimit(invalid), LDS::ERROR_INVALID_VALUE);
        EXPECT_FLOAT_EQ(decoder_.duty_limit(), 0.3f);
    }

    EXPECT_EQ(decoder_.setMotorDutyLimit(0.8f), LDS::RESULT_OK);
    decoder_.init();
    ASSERT_EQ(decoder_.start(), LDS::RESULT_OK);
    EXPECT_FLOAT_EQ(decoder_.duty_limit(), 0.8f);
    EXPECT_FLOAT_EQ(decoder_.pwm(), 0.5f);
    EXPECT_FLOAT_EQ(decoder_.last_pwm(), 0.5f);

    EXPECT_EQ(decoder_.setMotorDutyLimit(0.3f), LDS::ERROR_NOT_READY);
    EXPECT_FLOAT_EQ(decoder_.duty_limit(), 0.8f);

    ASSERT_EQ(decoder_.stop(), LDS::RESULT_OK);
    decoder_.init();
    ASSERT_EQ(decoder_.start(), LDS::RESULT_OK);
    EXPECT_FLOAT_EQ(decoder_.duty_limit(), 0.8f);
    EXPECT_FLOAT_EQ(decoder_.pwm(), 0.5f);
    EXPECT_FLOAT_EQ(decoder_.last_pwm(), 0.5f);

    ASSERT_EQ(decoder_.stop(), LDS::RESULT_OK);
    ASSERT_EQ(decoder_.setMotorDutyLimit(1.0f), LDS::RESULT_OK);
    decoder_.init();
    ASSERT_EQ(decoder_.start(), LDS::RESULT_OK);
    EXPECT_FLOAT_EQ(decoder_.duty_limit(), 1.0f);
    EXPECT_FLOAT_EQ(decoder_.pwm(), 0.5f);
}

TEST_F(Lds02rrDriverTest, MissedFeedbackDoesNotIntegrateTheLastSpeedAgain) {
    feed(make_packet(0xa0, 4.0f));
    ASSERT_NEAR(decoder_.rpm(), 240.0f, 0.001f);
    ASSERT_FALSE(decoder_.speed_pending());
    const float duty_with_fresh_feedback = decoder_.pwm();
    ASSERT_GT(duty_with_fresh_feedback, 0.5f);

    for (uint32_t now = 1020; now <= 2000; now += 20) {
        fake_millis = now;
        decoder_.loop();
        EXPECT_FLOAT_EQ(decoder_.pwm(), duty_with_fresh_feedback);
    }
}

TEST_F(Lds02rrDriverTest, EarlyComputeKeepsFreshSamplePendingUntilSamplePeriod) {
    feed(make_packet(0xa0, 5.0f));
    ASSERT_FALSE(decoder_.speed_pending());
    ASSERT_FLOAT_EQ(decoder_.pwm(), 0.5f);

    fake_millis += 5;
    feed(make_packet(0xa1, 6.0f));
    EXPECT_NEAR(decoder_.rpm(), 360.0f, 0.001f);
    EXPECT_TRUE(decoder_.speed_pending());
    EXPECT_FLOAT_EQ(decoder_.pwm(), 0.5f);

    fake_millis = 1020;
    decoder_.loop();
    EXPECT_FALSE(decoder_.speed_pending());
    EXPECT_NEAR(decoder_.pwm(), 0.3188f, 0.001f);
}

TEST_F(Lds02rrDriverTest, DuplicateAndBackwardPacketsCannotChangePidOrEmitPoints) {
    feed(make_packet(0xa0, 5.0f));
    ASSERT_EQ(point_angles.size(), 4u);
    const float accepted_rpm = decoder_.rpm();
    const float accepted_pwm = decoder_.pwm();

    fake_millis += 20;
    feed(make_packet(0xa0, 12.5f)); // Duplicate index with a valid, extreme speed.
    EXPECT_NEAR(decoder_.rpm(), accepted_rpm, 0.001f);
    EXPECT_FLOAT_EQ(decoder_.pwm(), accepted_pwm);
    EXPECT_EQ(point_angles.size(), 4u);

    feed(make_packet(0xa2, 5.0f)); // Forward gap is allowed.
    ASSERT_EQ(point_angles.size(), 8u);
    const float rpm_after_gap = decoder_.rpm();
    const float pwm_after_gap = decoder_.pwm();
    fake_millis += 20;
    feed(make_packet(0xa1, 12.5f)); // Backwards packet does not move the baseline.
    EXPECT_NEAR(decoder_.rpm(), rpm_after_gap, 0.001f);
    EXPECT_FLOAT_EQ(decoder_.pwm(), pwm_after_gap);
    EXPECT_EQ(point_angles.size(), 8u);

    feed(make_packet(0xa3, 5.0f)); // Next packet remains forward from accepted index 2.
    EXPECT_EQ(point_angles.size(), 12u);
    EXPECT_EQ(packet_callbacks, 5u);
    EXPECT_EQ(invalid_packet_errors, 2u);
    EXPECT_EQ(checksum_errors, 0u);
}

TEST_F(Lds02rrDriverTest, AcceptedSequenceAllowsNearBoundaryWrap) {
    feed(make_packet(0xf8, 5.0f));
    feed(make_packet(0xf9, 5.0f));
    feed(make_packet(0xa5, 5.0f)); // Lost indices 0..4 still allow forward wrap.
    feed(make_packet(0xa6, 5.0f));

    EXPECT_EQ(packet_callbacks, 4u);
    EXPECT_EQ(point_angles.size(), 16u);
    EXPECT_EQ(invalid_packet_errors, 0u);
    EXPECT_EQ(checksum_errors, 0u);
}

TEST_F(Lds02rrDriverTest, InvalidIndexCannotRebaselineARepeatedOldIndex) {
    feed(make_packet(0xa0, 5.0f));
    ASSERT_NEAR(decoder_.rpm(), 300.0f, 0.001f);
    ASSERT_EQ(point_angles.size(), 4u);

    fake_millis += 20;
    feed(make_packet(0x9f, 12.5f));
    feed(make_packet(0xa0, 12.5f)); // Old index remains duplicate after invalid input.
    EXPECT_NEAR(decoder_.rpm(), 300.0f, 0.001f);
    EXPECT_FLOAT_EQ(decoder_.pwm(), 0.5f);
    EXPECT_EQ(point_angles.size(), 4u);
    EXPECT_EQ(invalid_packet_errors, 2u);

    feed(make_packet(0xa1, 5.0f)); // Forward progress recovers from the rejected records.
    EXPECT_NEAR(decoder_.rpm(), 300.0f, 0.001f);
    EXPECT_EQ(point_angles.size(), 8u);
}

TEST_F(Lds02rrDriverTest, PendingPidMeasurementSurvivesMillisWrap) {
    ASSERT_EQ(decoder_.stop(), LDS::RESULT_OK);
    fake_millis = 0xfffffff0UL;
    decoder_.init();
    decoder_.setScanTargetFreqHz(5.0f);
    ASSERT_EQ(decoder_.start(), LDS::RESULT_OK);

    feed(make_packet(0xa0, 5.0f));
    ASSERT_FLOAT_EQ(decoder_.pwm(), 0.5f);
    fake_millis = 0xfffffff5UL;
    feed(make_packet(0xa1, 6.0f));
    ASSERT_TRUE(decoder_.speed_pending());
    EXPECT_FLOAT_EQ(decoder_.pwm(), 0.5f);

    fake_millis = 4;
    decoder_.loop();
    EXPECT_FALSE(decoder_.speed_pending());
    EXPECT_NEAR(decoder_.pwm(), 0.3188f, 0.001f);
}
