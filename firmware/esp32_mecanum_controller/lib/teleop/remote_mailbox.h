#pragma once

#include <atomic>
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
        pending_.set_source = true;
        pending_.source = source;
    }

    void set_buffer(uint32_t session, uint64_t now_ms, bool enabled, uint8_t cm) {
        std::lock_guard<Lock> guard(lock_);
        pending_.set_buffer = true;
        pending_.buffer_enabled = enabled;
        pending_.buffer_cm = cm;
        pending_.buffer_session = session;
        pending_.buffer_received_ms = now_ms;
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
    Lock lock_;
    std::atomic<bool> stop_{false};
    RemoteInput pending_{};
};
