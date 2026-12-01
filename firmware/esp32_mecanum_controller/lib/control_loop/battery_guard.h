#pragma once

#include <cstdint>

// Battery state for remote motion. Motor load sags the pack voltage briefly,
// so a level only drops after it has held for kHoldMs, and only recovers
// kHysteresisV above its threshold. A non-positive reading means the motor
// driver cannot report the battery; other interlocks own that case.
class BatteryGuard {
public:
    enum class Level : uint8_t { Ok, Low, Critical };

    static constexpr uint32_t kHoldMs = 2000;
    static constexpr float kHysteresisV = 0.1f;

    BatteryGuard(float low_v, float critical_v) : low_v_(low_v), critical_v_(critical_v) {}

    Level update(float volts, uint64_t now_ms) {
        if (!(volts > 0.5f)) {
            below_low_since_ = below_critical_since_ = kNever;
            return level_;
        }
        track(volts < critical_v_, below_critical_since_, now_ms);
        track(volts < low_v_, below_low_since_, now_ms);
        if (held(below_critical_since_, now_ms)) {
            level_ = Level::Critical;
        } else if (level_ == Level::Critical && volts < critical_v_ + kHysteresisV) {
            // stay critical until clearly recovered
        } else if (held(below_low_since_, now_ms)) {
            level_ = Level::Low;
        } else if (level_ != Level::Ok && volts < low_v_ + kHysteresisV) {
            level_ = Level::Low;
        } else {
            level_ = Level::Ok;
        }
        return level_;
    }

    Level level() const { return level_; }
    // Auto, return home and other autonomous motion need a healthy pack.
    bool autonomous_ok() const { return level_ == Level::Ok; }
    // Any remote motion stops on a critical pack; the PS4 operator can still drive.
    bool remote_ok() const { return level_ != Level::Critical; }

private:
    static constexpr uint64_t kNever = UINT64_MAX;

    static void track(bool below, uint64_t& since, uint64_t now_ms) {
        if (!below) since = kNever;
        else if (since == kNever) since = now_ms;
    }
    static bool held(uint64_t since, uint64_t now_ms) {
        return since != kNever && now_ms - since >= kHoldMs;
    }

    float low_v_;
    float critical_v_;
    Level level_ = Level::Ok;
    uint64_t below_low_since_ = kNever;
    uint64_t below_critical_since_ = kNever;
};
