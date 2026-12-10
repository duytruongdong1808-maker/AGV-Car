#include <gtest/gtest.h>

#include <cstdint>

#include "control_loop/encoder_start_assist.h"

namespace {

static_assert(!orc_profile::kEncoderStartAssistEnabled,
              "native and normal firmware builds must leave the trial disabled");

EncoderStartAssistInput stopped_sample(uint32_t now_us) {
    EncoderStartAssistInput input;
    input.now_us = now_us;
    input.encoder_sample_us = now_us;
    input.armed = true;
    input.zero_command = true;
    input.encoder_sample_valid = true;
    input.odometry_valid = true;
    return input;
}

void establish_baseline(EncoderStartAssist& assist, uint32_t& now_us) {
    assist.update(stopped_sample(now_us));
    now_us += 100000;
    const auto result = assist.update(stopped_sample(now_us));
    ASSERT_EQ(result.state, EncoderStartAssistState::kReady);
}

EncoderStartAssistOutput begin_forward(EncoderStartAssist& assist,
                                       uint32_t now_us) {
    EncoderStartAssistInput input = stopped_sample(now_us);
    input.zero_command = false;
    input.auto_motion_allowed = true;
    input.target = {0.10f, 0.0f, 0.0f};
    return assist.update(input);
}

TEST(EncoderStartAssistTest, FollowsDutyTimelineAndStopsAtEightSeconds) {
    EncoderStartAssist assist(true);
    uint32_t now_us = 100000;
    establish_baseline(assist, now_us);
    now_us += 20000;
    const auto start_result = begin_forward(assist, now_us);
    ASSERT_FLOAT_EQ(start_result.duty_floor, 0.70f);
    EXPECT_FLOAT_EQ(start_result.release_progress, 0.0f);

    struct Case { uint32_t elapsed_us; float duty; };
    const Case cases[] = {
        {1999000, 0.70f}, {2000000, 0.80f}, {3999000, 0.80f},
        {4000000, 0.90f}, {5999000, 0.90f}, {6000000, 1.00f},
        {7999000, 1.00f},
    };
    const uint32_t started = now_us;
    for (const Case& item : cases) {
        EncoderStartAssistInput input = stopped_sample(started + item.elapsed_us);
        input.zero_command = false;
        input.auto_motion_allowed = true;
        input.target = {0.10f, 0.0f, 0.0f};
        const auto result = assist.update(input);
        EXPECT_FLOAT_EQ(result.duty_floor, item.duty) << item.elapsed_us;
        EXPECT_FALSE(result.stop_and_disarm) << item.elapsed_us;
    }

    EncoderStartAssistInput deadline = stopped_sample(started + 8000000);
    deadline.zero_command = false;
    deadline.auto_motion_allowed = true;
    deadline.target = {0.10f, 0.0f, 0.0f};
    const auto result = assist.update(deadline);
    EXPECT_EQ(result.state, EncoderStartAssistState::kStalled);
    EXPECT_TRUE(result.startup_stall);
    EXPECT_TRUE(result.stop_and_disarm);
    EXPECT_FLOAT_EQ(result.duty_floor, 0.0f);

    deadline.armed = false;
    const auto terminal = assist.update(deadline);
    EXPECT_TRUE(terminal.startup_stall);
    EXPECT_FALSE(terminal.stop_and_disarm);
}

TEST(EncoderStartAssistTest, ConfirmsBothWheelsFromDistinctForwardSamples) {
    EncoderStartAssist assist(true);
    uint32_t now_us = 100000;
    establish_baseline(assist, now_us);
    now_us += 20000;
    ASSERT_EQ(begin_forward(assist, now_us).state,
              EncoderStartAssistState::kBoosting);

    EncoderStartAssistInput input = stopped_sample(now_us + 20000);
    input.zero_command = false;
    input.auto_motion_allowed = true;
    input.target = {0.10f, 0.0f, 0.0f};
    input.delta_e1_ticks = 1;
    input.delta_e2_ticks = 1;
    auto result = assist.update(input);
    EXPECT_EQ(result.state, EncoderStartAssistState::kBoosting);

    input.now_us += 20000;
    input.encoder_sample_us += 20000;
    input.delta_e1_ticks = 1;
    input.delta_e2_ticks = 0;
    result = assist.update(input);
    EXPECT_EQ(result.state, EncoderStartAssistState::kBoosting);

    input.now_us += 20000;
    input.encoder_sample_us += 20000;
    input.delta_e1_ticks = 0;
    input.delta_e2_ticks = 1;
    result = assist.update(input);
    EXPECT_EQ(result.state, EncoderStartAssistState::kHandback);
    EXPECT_FLOAT_EQ(result.duty_floor, 0.70f);
    EXPECT_FLOAT_EQ(result.release_progress, 0.0f);

    input.now_us += 125000;
    input.encoder_sample_us += 125000;
    input.delta_e1_ticks = 0;
    input.delta_e2_ticks = 0;
    result = assist.update(input);
    EXPECT_EQ(result.state, EncoderStartAssistState::kHandback);
    EXPECT_NEAR(result.release_progress, 0.5f, 1e-6f);

    input.now_us += 125000;
    input.encoder_sample_us += 125000;
    result = assist.update(input);
    EXPECT_EQ(result.state, EncoderStartAssistState::kComplete);
    EXPECT_FLOAT_EQ(result.duty_floor, 0.0f);
    EXPECT_FLOAT_EQ(result.release_progress, 1.0f);
}

TEST(EncoderStartAssistTest, ConfirmationAtAStepBoundaryPrecedesDutyIncrease) {
    EncoderStartAssist assist(true);
    uint32_t now_us = 100000;
    establish_baseline(assist, now_us);
    now_us += 20000;
    ASSERT_EQ(begin_forward(assist, now_us).duty_floor, 0.70f);

    EncoderStartAssistInput input = stopped_sample(now_us + 1980000);
    input.zero_command = false;
    input.auto_motion_allowed = true;
    input.target = {0.10f, 0.0f, 0.0f};
    input.delta_e1_ticks = 1;
    input.delta_e2_ticks = 1;
    ASSERT_EQ(assist.update(input).state, EncoderStartAssistState::kBoosting);

    input.now_us = now_us + 2000000;
    input.encoder_sample_us = input.now_us;
    input.delta_e1_ticks = 1;
    input.delta_e2_ticks = 1;
    const auto confirmed = assist.update(input);
    EXPECT_EQ(confirmed.state, EncoderStartAssistState::kHandback);
    EXPECT_FALSE(confirmed.startup_stall);
    EXPECT_FLOAT_EQ(confirmed.duty_floor, 0.70f);
    EXPECT_FLOAT_EQ(confirmed.release_progress, 0.0f);
}

TEST(EncoderStartAssistTest, ConfirmationAtDeadlineBoundaryWinsOverStall) {
    EncoderStartAssist assist(true);
    uint32_t now_us = 100000;
    establish_baseline(assist, now_us);
    now_us += 20000;
    ASSERT_EQ(begin_forward(assist, now_us).state,
              EncoderStartAssistState::kBoosting);

    EncoderStartAssistInput input = stopped_sample(now_us + 7980000);
    input.zero_command = false;
    input.auto_motion_allowed = true;
    input.target = {0.10f, 0.0f, 0.0f};
    input.delta_e1_ticks = 1;
    input.delta_e2_ticks = 1;
    ASSERT_EQ(assist.update(input).state, EncoderStartAssistState::kBoosting);

    input.now_us = now_us + 8000000;
    input.encoder_sample_us = input.now_us;
    input.delta_e1_ticks = 1;
    input.delta_e2_ticks = 1;
    const auto confirmed = assist.update(input);
    EXPECT_EQ(confirmed.state, EncoderStartAssistState::kHandback);
    EXPECT_FALSE(confirmed.startup_stall);
    EXPECT_FLOAT_EQ(confirmed.duty_floor, 0.70f);
}

TEST(EncoderStartAssistTest, ConfirmationSampleAfterDeadlineCannotBeatStall) {
    EncoderStartAssist assist(true);
    uint32_t now_us = 100000;
    establish_baseline(assist, now_us);
    now_us += 20000;
    ASSERT_EQ(begin_forward(assist, now_us).state,
              EncoderStartAssistState::kBoosting);

    EncoderStartAssistInput input = stopped_sample(now_us + 7980000);
    input.zero_command = false;
    input.auto_motion_allowed = true;
    input.target = {0.10f, 0.0f, 0.0f};
    input.delta_e1_ticks = 1;
    input.delta_e2_ticks = 1;
    ASSERT_EQ(assist.update(input).state, EncoderStartAssistState::kBoosting);

    input.now_us = now_us + 8000500;
    input.encoder_sample_us = input.now_us;
    input.delta_e1_ticks = 1;
    input.delta_e2_ticks = 1;
    const auto late = assist.update(input);
    EXPECT_EQ(late.state, EncoderStartAssistState::kStalled);
    EXPECT_TRUE(late.startup_stall);
    EXPECT_TRUE(late.stop_and_disarm);
    EXPECT_FLOAT_EQ(late.duty_floor, 0.0f);
}

TEST(EncoderStartAssistTest, PartialMovementHoldsTheCurrentDutyTier) {
    EncoderStartAssist assist(true);
    uint32_t now_us = 100000;
    establish_baseline(assist, now_us);
    now_us += 20000;
    ASSERT_EQ(begin_forward(assist, now_us).state,
              EncoderStartAssistState::kBoosting);

    EncoderStartAssistInput input = stopped_sample(now_us + 500000);
    input.zero_command = false;
    input.auto_motion_allowed = true;
    input.target = {0.10f, 0.0f, 0.0f};
    input.delta_e1_ticks = 1;
    auto result = assist.update(input);
    EXPECT_FLOAT_EQ(result.duty_floor, 0.70f);

    input.now_us = now_us + 2000000;
    input.encoder_sample_us = input.now_us;
    input.delta_e1_ticks = 0;
    result = assist.update(input);
    EXPECT_EQ(result.state, EncoderStartAssistState::kBoosting);
    EXPECT_FLOAT_EQ(result.duty_floor, 0.70f);

    input.now_us = now_us + 4000000;
    input.encoder_sample_us = input.now_us;
    result = assist.update(input);
    EXPECT_FLOAT_EQ(result.duty_floor, 0.70f);
}

TEST(EncoderStartAssistTest, WrongDirectionAbortsAndRequestsDisarm) {
    EncoderStartAssist assist(true);
    uint32_t now_us = 100000;
    establish_baseline(assist, now_us);
    now_us += 20000;
    begin_forward(assist, now_us);

    EncoderStartAssistInput input = stopped_sample(now_us + 20000);
    input.zero_command = false;
    input.auto_motion_allowed = true;
    input.target = {0.10f, 0.0f, 0.0f};
    input.delta_e2_ticks = -1;
    const auto result = assist.update(input);
    EXPECT_EQ(result.state, EncoderStartAssistState::kAborted);
    EXPECT_TRUE(result.stop_and_disarm);
    EXPECT_FALSE(result.startup_stall);
    EXPECT_FLOAT_EQ(result.duty_floor, 0.0f);
}

TEST(EncoderStartAssistTest, DuplicateSamplesDoNotConfirmAndStaleFeedbackAborts) {
    EncoderStartAssist assist(true);
    uint32_t now_us = 100000;
    establish_baseline(assist, now_us);
    now_us += 20000;
    begin_forward(assist, now_us);

    EncoderStartAssistInput input = stopped_sample(now_us + 20000);
    input.zero_command = false;
    input.auto_motion_allowed = true;
    input.target = {0.10f, 0.0f, 0.0f};
    input.delta_e1_ticks = 2;
    input.delta_e2_ticks = 2;
    auto result = assist.update(input);
    ASSERT_EQ(result.state, EncoderStartAssistState::kBoosting);

    input.now_us += 20000;
    input.encoder_sample_valid = true;
    input.odometry_valid = false;
    input.delta_e1_ticks = 2;
    input.delta_e2_ticks = 2;
    result = assist.update(input);  // same sample timestamp, not new evidence
    EXPECT_EQ(result.state, EncoderStartAssistState::kBoosting);
    EXPECT_FALSE(result.stop_and_disarm);

    input.now_us += 100001;
    result = assist.update(input);  // the repeated sample is now stale
    EXPECT_EQ(result.state, EncoderStartAssistState::kAborted);
    EXPECT_TRUE(result.stop_and_disarm);
}

TEST(EncoderStartAssistTest, RequiresFreshBaselineAndEligibleAutoForwardTarget) {
    EncoderStartAssist assist(true);
    uint32_t now_us = 100000;
    auto invalid = stopped_sample(now_us);
    invalid.odometry_valid = false;
    assist.update(invalid);
    now_us += 100000;
    auto valid = stopped_sample(now_us);
    EXPECT_EQ(assist.update(valid).state,
              EncoderStartAssistState::kWaitingForBaseline);

    now_us += 100000;
    valid = stopped_sample(now_us);
    EXPECT_EQ(assist.update(valid).state, EncoderStartAssistState::kReady);

    auto candidate = stopped_sample(now_us + 20000);
    candidate.zero_command = false;
    candidate.auto_motion_allowed = false;
    candidate.target = {0.10f, 0.0f, 0.0f};
    EXPECT_NE(assist.update(candidate).state,
              EncoderStartAssistState::kBoosting);

    candidate.now_us += 100000;
    candidate.encoder_sample_us += 100000;
    candidate.auto_motion_allowed = true;
    candidate.target = {0.099f, 0.0f, 0.0f};
    EXPECT_NE(assist.update(candidate).state,
              EncoderStartAssistState::kBoosting);

    candidate.target = {0.10f, 0.02f, 0.0f};
    candidate.now_us += 20000;
    candidate.encoder_sample_us += 20000;
    EXPECT_NE(assist.update(candidate).state,
              EncoderStartAssistState::kBoosting);

    candidate.target = {0.10f, 0.0f, 0.06f};
    candidate.now_us += 20000;
    candidate.encoder_sample_us += 20000;
    EXPECT_NE(assist.update(candidate).state,
              EncoderStartAssistState::kBoosting);
}

TEST(EncoderStartAssistTest, RetainsStationaryBaselineThroughSubthresholdForwardRamp) {
    EncoderStartAssist assist(true);
    uint32_t now_us = 100000;
    establish_baseline(assist, now_us);

    const float ramp[] = {0.025f, 0.050f, 0.075f};
    for (float vx : ramp) {
        now_us += 20000;
        EncoderStartAssistInput input = stopped_sample(now_us);
        input.zero_command = false;
        input.auto_motion_allowed = true;
        input.target = {vx, 0.0f, 0.0f};
        const auto result = assist.update(input);
        EXPECT_EQ(result.state, EncoderStartAssistState::kReady);
        EXPECT_FLOAT_EQ(result.duty_floor, 0.0f);
    }

    now_us += 20000;
    const auto start = begin_forward(assist, now_us);
    EXPECT_EQ(start.state, EncoderStartAssistState::kBoosting);
    EXPECT_FLOAT_EQ(start.duty_floor, 0.70f);
}

TEST(EncoderStartAssistTest, ZeroResumeCannotStartAgainUntilANewArmAndBaseline) {
    EncoderStartAssist assist(true);
    uint32_t now_us = 100000;
    establish_baseline(assist, now_us);
    now_us += 20000;
    begin_forward(assist, now_us);

    EncoderStartAssistInput input = stopped_sample(now_us + 20000);
    input.zero_command = true;
    const auto interrupted = assist.update(input);
    EXPECT_EQ(interrupted.state, EncoderStartAssistState::kAborted);
    EXPECT_FLOAT_EQ(interrupted.duty_floor, 0.0f);

    input.now_us += 20000;
    input.encoder_sample_us += 20000;
    input.zero_command = false;
    input.auto_motion_allowed = true;
    input.target = {0.10f, 0.0f, 0.0f};
    EXPECT_EQ(assist.update(input).state, EncoderStartAssistState::kAborted);

    input.armed = false;
    input.zero_command = true;
    input.auto_motion_allowed = false;
    input.target = {};
    assist.update(input);
    input.armed = true;
    input.now_us += 20000;
    input.encoder_sample_us += 20000;
    const auto rearmed = assist.update(input);
    EXPECT_TRUE(rearmed.new_arm_episode);
    EXPECT_EQ(rearmed.state, EncoderStartAssistState::kWaitingForBaseline);
}

TEST(EncoderStartAssistTest, MicrosWrapDoesNotChangeTheDutySchedule) {
    EncoderStartAssist assist(true);
    uint32_t now_us = UINT32_MAX - 50000u;
    establish_baseline(assist, now_us);
    now_us += 20000;
    ASSERT_FLOAT_EQ(begin_forward(assist, now_us).duty_floor, 0.70f);

    EncoderStartAssistInput input = stopped_sample(now_us + 2000000u);
    input.zero_command = false;
    input.auto_motion_allowed = true;
    input.target = {0.10f, 0.0f, 0.0f};
    EXPECT_FLOAT_EQ(assist.update(input).duty_floor, 0.80f);
}

TEST(EncoderStartAssistTest, DisabledPolicyNeverRequestsAFloor) {
    EncoderStartAssist assist(false);
    EncoderStartAssistInput input = stopped_sample(100000);
    auto result = assist.update(input);
    EXPECT_EQ(result.state, EncoderStartAssistState::kDisabled);
    input.now_us += 100000;
    input.encoder_sample_us += 100000;
    result = assist.update(input);
    EXPECT_FLOAT_EQ(result.duty_floor, 0.0f);
}

}  // namespace
