#pragma once

#include <cstdint>

// Wrap-safe retry schedule shared by hardware reconnect code and native tests.
class ReconnectBackoff {
public:
    explicit ReconnectBackoff(uint32_t delay_us) : delay_us_(delay_us) {}

    bool due(uint32_t now_us) const {
        return !scheduled_ || static_cast<int32_t>(now_us - next_attempt_us_) >= 0;
    }

    void schedule(uint32_t now_us) {
        next_attempt_us_ = now_us + delay_us_;
        scheduled_ = true;
    }

    void reset() { scheduled_ = false; }
    uint32_t next_attempt_us() const { return next_attempt_us_; }

private:
    uint32_t delay_us_;
    uint32_t next_attempt_us_ = 0;
    bool scheduled_ = false;
};

// Retry policy for tasks or services that may fail to start. Units are
// supplied by the caller; signed deadline comparison keeps wraparound safe.
class TaskStartRetry {
public:
    explicit TaskStartRetry(uint32_t retry_delay) : retry_delay_(retry_delay) {}

    bool due(uint32_t now) const {
        return !started_ &&
               (!scheduled_ || static_cast<int32_t>(now - next_attempt_) >= 0);
    }

    void failed(uint32_t now) {
        next_attempt_ = now + retry_delay_;
        scheduled_ = true;
    }

    void succeeded() {
        scheduled_ = false;
        started_ = true;
    }
    bool started() const { return started_; }
    uint32_t next_attempt() const { return next_attempt_; }

private:
    uint32_t retry_delay_;
    uint32_t next_attempt_ = 0;
    bool scheduled_ = false;
    bool started_ = false;
};

// Rebase vTaskDelayUntil's previous-wake stamp past missed periods. The next
// delay always targets a future tick rather than replaying old deadlines.
template <typename Tick>
Tick skip_missed_task_periods(Tick& previous_wake, Tick now, Tick period) {
    if (period == 0) return 0;
    const Tick elapsed = static_cast<Tick>(now - previous_wake);
    const Tick skipped = elapsed / period;
    previous_wake += skipped * period;
    return skipped;
}

// Detects a stall only when the control task returns. The independently
// registered ESP32 TWDT remains responsible for detecting a hung task.
class RuntimeHeartbeat {
public:
    explicit RuntimeHeartbeat(uint32_t timeout_us) : timeout_us_(timeout_us) {}

    void feed(uint32_t now_us) {
        last_feed_us_ = now_us;
        fed_ = true;
    }

    bool alive(uint32_t now_us) const {
        return fed_ && static_cast<uint32_t>(now_us - last_feed_us_) < timeout_us_;
    }

    void reset() { fed_ = false; }

private:
    uint32_t timeout_us_;
    uint32_t last_feed_us_ = 0;
    bool fed_ = false;
};
