#pragma once

#include <atomic>
#include <cmath>
#include <mutex>

#include "teleop/remote_lease.h"

// One Wi-Fi producer, one control consumer. Keep the command preceding ARM
// separately so a later CMD cannot qualify an earlier request.
template <typename Lock>
class RemoteMailbox {
public:
    void replace_session(uint32_t session) {
        std::lock_guard<Lock> guard(lock_);
        pending_ = {};
        pending_.session = session;
        pending_.replaced = true;
    }

    void command(const RemoteCommand& cmd) {
        std::lock_guard<Lock> guard(lock_);
        if (!twist_is_finite(cmd.twist)) {
            pending_.invalid = true;
            return;
        }
        pending_.startup_assist_interrupted =
            pending_.startup_assist_interrupted || command_interrupts_start_assist(cmd);
        const uint64_t first = pending_.latest.seq ? pending_.latest.first_ms : cmd.received_ms;
        pending_.latest = cmd;
        pending_.latest.first_ms = first;
    }

    void set_source(ControlSource source) {
        std::lock_guard<Lock> guard(lock_);
        const uint32_t session = pending_.session;
        const bool replaced = pending_.replaced;
        const bool invalid = pending_.invalid;
        pending_ = {};
        pending_.session = session;
        pending_.replaced = replaced;
        pending_.invalid = invalid;
        pending_.startup_assist_interrupted = true;
        pending_.set_source = true;
        pending_.source = source;
    }

    void invalid_command() {
        std::lock_guard<Lock> guard(lock_);
        pending_.invalid = true;
    }

    void arm(uint64_t ms) {
        std::lock_guard<Lock> guard(lock_);
        if (pending_.latest.seq) pending_.before_arm = pending_.latest;
        pending_.latest = {};
        pending_.arm = true;
        pending_.arm_ms = ms;
    }

    void stop() { stop_.store(true, std::memory_order_release); }

    RemoteInput take() {
        std::lock_guard<Lock> guard(lock_);
        RemoteInput result = pending_;
        pending_ = {};
        result.stop = stop_.exchange(false, std::memory_order_acq_rel);
        return result;
    }

private:
    static bool command_interrupts_start_assist(const RemoteCommand& cmd) {
        return !cmd.auto_mode ||
               cmd.twist.vx < orc_profile::kEncoderStartAssistMinVxMps ||
               std::fabs(cmd.twist.vy) > orc_profile::kEncoderStartAssistMaxAbsVyMps ||
               std::fabs(cmd.twist.wz) > orc_profile::kEncoderStartAssistMaxAbsWzRadps;
    }

    Lock lock_;
    std::atomic<bool> stop_{false};
    RemoteInput pending_{};
};
