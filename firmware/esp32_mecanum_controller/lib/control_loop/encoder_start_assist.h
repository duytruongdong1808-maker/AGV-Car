#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "hardware_map.h"
#include "mecanum/mecanum.h"

enum class EncoderStartAssistState : uint8_t {
    kDisabled,
    kIdle,
    kWaitingForBaseline,
    kReady,
    kBoosting,
    kHandback,
    kComplete,
    kAborted,
    kStalled,
};

inline const char* encoder_start_assist_state_name(EncoderStartAssistState state) {
    switch (state) {
        case EncoderStartAssistState::kDisabled: return "disabled";
        case EncoderStartAssistState::kIdle: return "idle";
        case EncoderStartAssistState::kWaitingForBaseline: return "waiting-baseline";
        case EncoderStartAssistState::kReady: return "ready";
        case EncoderStartAssistState::kBoosting: return "boosting";
        case EncoderStartAssistState::kHandback: return "handback";
        case EncoderStartAssistState::kComplete: return "complete";
        case EncoderStartAssistState::kAborted: return "aborted";
        case EncoderStartAssistState::kStalled: return "stalled";
    }
    return "unknown";
}

struct EncoderStartAssistInput {
    uint32_t now_us = 0;
    uint32_t encoder_sample_us = 0;
    bool armed = false;
    bool auto_motion_allowed = false;
    bool boost_clearance_allowed = true;
    bool command_interrupted = false;
    bool zero_command = false;
    bool encoder_sample_valid = false;
    bool odometry_valid = false;
    bool odometry_outlier = false;
    int64_t delta_e1_ticks = 0;
    int64_t delta_e2_ticks = 0;
    TwistCmd target{};
};

struct EncoderStartAssistOutput {
    EncoderStartAssistState state = EncoderStartAssistState::kIdle;
    float duty_floor = 0.0f;
    float release_progress = 1.0f;
    bool stop_and_disarm = false;
    bool startup_stall = false;
    bool new_arm_episode = false;
};

// Bounded, non-blocking assist for a guarded, pure-forward Auto start. This
// state machine sees local sample timestamps and polarity-corrected odometry;
// it never writes a motor or changes nominal control output itself.
class EncoderStartAssist {
public:
    explicit EncoderStartAssist(bool enabled)
        : enabled_(enabled),
          state_(enabled ? EncoderStartAssistState::kIdle
                         : EncoderStartAssistState::kDisabled) {}

    EncoderStartAssistOutput update(const EncoderStartAssistInput& input) {
        EncoderStartAssistOutput output;
        if (!enabled_) {
            state_ = EncoderStartAssistState::kDisabled;
            return current_output(output);
        }

        const bool new_arm_episode = input.armed && !was_armed_;
        was_armed_ = input.armed;
        if (new_arm_episode) reset_for_new_arm();

        if (!input.armed) {
            if (attempt_active()) abort_attempt();
            else if (state_ != EncoderStartAssistState::kStalled &&
                     state_ != EncoderStartAssistState::kAborted &&
                     state_ != EncoderStartAssistState::kComplete) {
                state_ = EncoderStartAssistState::kIdle;
            }
            stop_and_disarm_ = false;
            return current_output(output, new_arm_episode);
        }

        if (attempt_active()) {
            update_attempt(input, output);
            return current_output(output, new_arm_episode);
        }

        if (attempt_consumed_) return current_output(output, new_arm_episode);

        if (state_ == EncoderStartAssistState::kReady && !input.zero_command) {
            if (target_is_assist_forward_shape(input.target) &&
                input.auto_motion_allowed && accept_stationary_sample(input) &&
                input.delta_e1_ticks == 0 && input.delta_e2_ticks == 0) {
                if (target_is_eligible(input.target) &&
                    input.boost_clearance_allowed) {
                    attempt_started_us_ = input.now_us;
                    duty_floor_ = orc_profile::kEncoderStartAssistInitialDuty;
                    attempted_motion_e1_ticks_ = 0;
                    attempted_motion_e2_ticks_ = 0;
                    e1_forward_samples_ = 0;
                    e2_forward_samples_ = 0;
                    attempt_consumed_ = true;
                    state_ = EncoderStartAssistState::kBoosting;
                }
            } else {
                reset_baseline();
            }
            return current_output(output, new_arm_episode);
        }

        if (!input.zero_command) {
            if (input.auto_motion_allowed &&
                target_is_assist_forward_shape(input.target)) {
                update_baseline(input);
            } else {
                reset_baseline();
            }
            return current_output(output, new_arm_episode);
        }

        update_baseline(input);
        return current_output(output, new_arm_episode);
    }

    EncoderStartAssistState state() const { return state_; }

    // Called when the motor adapter or control watchdog faults after the
    // policy decision but before the next normal sample.
    void abort_attempt() {
        if (attempt_active()) {
            attempt_consumed_ = true;
            state_ = EncoderStartAssistState::kAborted;
        }
        duty_floor_ = 0.0f;
    }

private:
    EncoderStartAssistOutput current_output(EncoderStartAssistOutput output,
                                             bool new_arm_episode = false) const {
        output.state = state_;
        output.duty_floor = attempt_active() ? duty_floor_ : 0.0f;
        output.release_progress = state_ == EncoderStartAssistState::kBoosting
                                      ? 0.0f : 1.0f;
        if (state_ == EncoderStartAssistState::kHandback) {
            const uint32_t elapsed = output_now_us_ - handback_started_us_;
            output.release_progress = std::min(
                1.0f, static_cast<float>(elapsed) /
                          orc_profile::kEncoderStartAssistHandbackUs);
        }
        output.stop_and_disarm = stop_and_disarm_;
        output.startup_stall = startup_stall_;
        output.new_arm_episode = new_arm_episode;
        return output;
    }

    bool attempt_active() const {
        return state_ == EncoderStartAssistState::kBoosting ||
               state_ == EncoderStartAssistState::kHandback;
    }

    static bool target_is_assist_forward_shape(const TwistCmd& target) {
        return std::isfinite(target.vx) && std::isfinite(target.vy) &&
               std::isfinite(target.wz) &&
               target.vx > 0.0f &&
               std::fabs(target.vy) <= orc_profile::kEncoderStartAssistMaxAbsVyMps &&
               std::fabs(target.wz) <= orc_profile::kEncoderStartAssistMaxAbsWzRadps;
    }

    static bool target_is_eligible(const TwistCmd& target) {
        return target_is_assist_forward_shape(target) &&
               target.vx >= orc_profile::kEncoderStartAssistMinVxMps;
    }

    bool sample_is_fresh(const EncoderStartAssistInput& input) const {
        return input.encoder_sample_valid &&
               input.now_us - input.encoder_sample_us <=
                   orc_profile::kEncoderStartAssistMaxSampleAgeUs;
    }

    bool sample_is_distinct(const EncoderStartAssistInput& input) {
        if (!have_last_sample_ || input.encoder_sample_us != last_sample_us_) {
            have_last_sample_ = true;
            last_sample_us_ = input.encoder_sample_us;
            return true;
        }
        return false;
    }

    bool accept_stationary_sample(const EncoderStartAssistInput& input) {
        if (!sample_is_fresh(input)) return false;
        const bool distinct = sample_is_distinct(input);
        return distinct && input.odometry_valid && !input.odometry_outlier;
    }

    void update_baseline(const EncoderStartAssistInput& input) {
        if (!sample_is_fresh(input)) {
            reset_baseline();
            return;
        }
        const bool distinct = sample_is_distinct(input);
        if (!distinct) return;
        if (!input.odometry_valid || input.odometry_outlier ||
            input.delta_e1_ticks != 0 || input.delta_e2_ticks != 0) {
            reset_baseline();
            return;
        }
        if (!baseline_started_) {
            baseline_started_ = true;
            baseline_started_sample_us_ = input.encoder_sample_us;
            baseline_samples_ = 1;
            state_ = EncoderStartAssistState::kWaitingForBaseline;
            return;
        }
        if (baseline_samples_ < UINT16_MAX) ++baseline_samples_;
        if (baseline_samples_ >= 2 &&
            input.encoder_sample_us - baseline_started_sample_us_ >=
                orc_profile::kEncoderStartAssistBaselineUs) {
            state_ = EncoderStartAssistState::kReady;
        }
    }

    void update_attempt(const EncoderStartAssistInput& input,
                        EncoderStartAssistOutput& output) {
        output_now_us_ = input.now_us;
        if (input.command_interrupted || !input.auto_motion_allowed ||
            !input.boost_clearance_allowed || !target_is_eligible(input.target)) {
            abort_attempt();
            return;
        }
        if (!sample_is_fresh(input)) {
            abort_for_feedback_failure(output);
            return;
        }

        const bool distinct = sample_is_distinct(input);
        const bool sample_within_deadline =
            input.encoder_sample_us - attempt_started_us_ <=
            orc_profile::kEncoderStartAssistDeadlineUs;
        if (distinct) {
            if (!input.odometry_valid || input.odometry_outlier ||
                input.delta_e1_ticks < 0 || input.delta_e2_ticks < 0) {
                abort_for_feedback_failure(output);
                return;
            }
            if (sample_within_deadline && input.delta_e1_ticks > 0) {
                attempted_motion_e1_ticks_ +=
                    static_cast<uint64_t>(input.delta_e1_ticks);
                if (e1_forward_samples_ < UINT16_MAX) ++e1_forward_samples_;
            }
            if (sample_within_deadline && input.delta_e2_ticks > 0) {
                attempted_motion_e2_ticks_ +=
                    static_cast<uint64_t>(input.delta_e2_ticks);
                if (e2_forward_samples_ < UINT16_MAX) ++e2_forward_samples_;
            }
        }

        if (state_ == EncoderStartAssistState::kHandback) {
            if (input.now_us - handback_started_us_ >=
                orc_profile::kEncoderStartAssistHandbackUs) {
                state_ = EncoderStartAssistState::kComplete;
                duty_floor_ = 0.0f;
            }
            return;
        }

        const bool both_turning =
            attempted_motion_e1_ticks_ >= orc_profile::kEncoderStartAssistMinForwardTicks &&
            attempted_motion_e2_ticks_ >= orc_profile::kEncoderStartAssistMinForwardTicks &&
            e1_forward_samples_ >= orc_profile::kEncoderStartAssistMinForwardSamples &&
            e2_forward_samples_ >= orc_profile::kEncoderStartAssistMinForwardSamples;
        if (both_turning) {
            state_ = EncoderStartAssistState::kHandback;
            handback_started_us_ = input.now_us;
            return;
        }

        const uint32_t elapsed = input.now_us - attempt_started_us_;
        if (elapsed >= orc_profile::kEncoderStartAssistDeadlineUs) {
            attempt_consumed_ = true;
            state_ = EncoderStartAssistState::kStalled;
            duty_floor_ = 0.0f;
            startup_stall_ = true;
            stop_and_disarm_ = true;
            return;
        }

        const bool any_movement = attempted_motion_e1_ticks_ != 0 ||
                                  attempted_motion_e2_ticks_ != 0;
        if (!any_movement) {
            const uint32_t steps = elapsed / orc_profile::kEncoderStartAssistStepUs;
            duty_floor_ = std::min(
                1.0f, orc_profile::kEncoderStartAssistInitialDuty +
                          orc_profile::kEncoderStartAssistDutyStep * steps);
        }
    }

    void abort_for_feedback_failure(EncoderStartAssistOutput& output) {
        attempt_consumed_ = true;
        state_ = EncoderStartAssistState::kAborted;
        duty_floor_ = 0.0f;
        stop_and_disarm_ = true;
        output.stop_and_disarm = true;
    }

    void reset_baseline() {
        baseline_started_ = false;
        baseline_started_sample_us_ = 0;
        baseline_samples_ = 0;
        state_ = EncoderStartAssistState::kWaitingForBaseline;
    }

    void reset_for_new_arm() {
        attempt_consumed_ = false;
        baseline_started_ = false;
        baseline_started_sample_us_ = 0;
        baseline_samples_ = 0;
        have_last_sample_ = false;
        last_sample_us_ = 0;
        attempted_motion_e1_ticks_ = 0;
        attempted_motion_e2_ticks_ = 0;
        e1_forward_samples_ = 0;
        e2_forward_samples_ = 0;
        attempt_started_us_ = 0;
        handback_started_us_ = 0;
        duty_floor_ = 0.0f;
        stop_and_disarm_ = false;
        startup_stall_ = false;
        state_ = EncoderStartAssistState::kWaitingForBaseline;
    }

    const bool enabled_;
    EncoderStartAssistState state_;
    bool was_armed_ = false;
    bool attempt_consumed_ = false;
    bool baseline_started_ = false;
    uint32_t baseline_started_sample_us_ = 0;
    uint16_t baseline_samples_ = 0;
    bool have_last_sample_ = false;
    uint32_t last_sample_us_ = 0;
    uint32_t attempt_started_us_ = 0;
    uint32_t handback_started_us_ = 0;
    uint32_t output_now_us_ = 0;
    float duty_floor_ = 0.0f;
    uint64_t attempted_motion_e1_ticks_ = 0;
    uint64_t attempted_motion_e2_ticks_ = 0;
    uint16_t e1_forward_samples_ = 0;
    uint16_t e2_forward_samples_ = 0;
    bool stop_and_disarm_ = false;
    bool startup_stall_ = false;
};
