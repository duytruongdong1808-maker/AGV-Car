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

// Runs one control update when due and advances past every missed period.
// The caller uses this instead of replaying stale ticks after a long stall.
class ControlTickScheduler {
public:
    explicit ControlTickScheduler(uint32_t period_us)
        : period_us_(period_us == 0 ? 1 : period_us) {}

    void reset(uint32_t now_us) { next_tick_us_ = now_us; }

    bool due_and_advance(uint32_t now_us) {
        if (static_cast<int32_t>(now_us - next_tick_us_) < 0) return false;
        const uint32_t elapsed_us = now_us - next_tick_us_;
        const uint32_t elapsed_periods = elapsed_us / period_us_ + 1;
        next_tick_us_ += elapsed_periods * period_us_;
        return true;
    }

    uint32_t next_tick_us() const { return next_tick_us_; }

private:
    const uint32_t period_us_;
    uint32_t next_tick_us_ = 0;
};
// Software liveness guard.  This is deliberately not advertised as an ESP32
// hardware watchdog: the hardware watchdog API is platform/toolchain-specific
// and remains a separate bring-up item.  The runtime uses this guard to stop
// motors if the cooperative loop returns after a long stall.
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
