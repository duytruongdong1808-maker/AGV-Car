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
