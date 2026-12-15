#pragma once

#include <cmath>
#include "bench_logic.h"
#include "packet_speed.h"

namespace lidar {
constexpr unsigned kM3Timer = 0;
constexpr unsigned kLidarPwmTimer = 1;
constexpr unsigned kM3Channels[2] = {0, 1};
constexpr unsigned kLidarPwmChannel = 2;
constexpr unsigned kM3Frequency = 1000;
constexpr unsigned kLidarPwmFrequency = 10000;
constexpr unsigned kM3Bits = 8;
constexpr unsigned kLidarPwmBits = 11;
constexpr uint32_t kLidarFullDutyRaw = 1u << kLidarPwmBits;

// 90 packets x 22 bytes x 10 UART bits at 115200 baud caps a complete stream
// at about 5.82 scans/s. Keep a 6.5 Hz software stop margin above the
// recommended 5–6 Hz range. Require three fresh readings across a 300 ms dwell.
constexpr float kLidarOverspeedHz = 6.5f;
constexpr uint32_t kLidarOverspeedDwellMs = 300;
constexpr uint8_t kLidarOverspeedMinimumSamples = 3;
// Host heartbeat (`ping`) deadlines. Wi-Fi runs tolerate short link drops;
// tune kWifiHeartbeatTimeoutMs on the real robot.
constexpr uint32_t kHostHeartbeatTimeoutMs = 4000;
constexpr uint32_t kWifiHeartbeatTimeoutMs = 10000;

// Hold host-facing scans during motor spin-up, without holding UART feedback
// or the on-board proximity guard. Frames that straddle the window are dropped.
constexpr uint32_t kLidarScanWarmupUs = 5000000u;
class ScanStreamWarmup {
public:
    void reset(uint32_t start_us) {
        start_us_ = start_us;
        open_ = false;
    }
    bool allow_frame(uint32_t frame_start_us) {
        if (!open_) {
            const uint32_t elapsed = frame_start_us - start_us_;
            // Unsigned subtraction handles micros() rollover. The upper bound
            // rejects an estimated frame start that predates the motor start.
            open_ = elapsed >= kLidarScanWarmupUs && elapsed < 0x80000000u;
        }
        return open_;
    }
private:
    uint32_t start_us_ = 0;
    bool open_ = false;
};

inline bool duty_limit_valid(float maximum) {
    return std::isfinite(maximum) && maximum > 0.0f && maximum <= 1.0f;
}

inline bool power_validated(float maximum) {
    return std::isfinite(maximum) && maximum > 0.0f && maximum <= 0.8f;
}

// Full 5 V TB6612 VM. The PID holds its start duty until the first speed
// packet, and 50% (2.5 V) did not break the LDS02RR motor away on the bench.
constexpr float kBenchMaxDuty = 1.0f;
inline bool bench_override(float measured, bool requested) {
    return measured == 0.0f && requested;
}
inline float effective_max_duty(float measured, bool requested) {
    if (power_validated(measured)) return measured;
    return bench_override(measured, requested) ? kBenchMaxDuty : 0.0f;
}

inline float limited_duty(float request, float maximum) {
    if (!duty_limit_valid(maximum) || !std::isfinite(request) || request <= 0) return 0;
    return request < maximum ? request : maximum;
}

// The bench override sets the available ceiling; fixed-full output is an
// explicit mode pinned at that ceiling. Symbolic STOP and direction callbacks bypass it.
inline float running_duty(float request, float measured, bool override_requested,
                          bool fixed_full = false) {
    if (!std::isfinite(request) || request < 0) return 0;
    if (fixed_full && bench_override(measured, override_requested)) return kBenchMaxDuty;
    return limited_duty(request, effective_max_duty(measured, override_requested));
}
inline float commanded_duty(float request, float measured, bool override_requested,
                            bool fixed_full, bool active) {
    return active ? running_duty(request, measured, override_requested, fixed_full) : 0.0f;
}

// Fixed-run mode: the startup ceiling breaks the motor away; once a speed
// packet proves rotation, hold this duty instead of following the PID.
// Zero keeps PID control. The ceiling and overspeed/underspeed stops still apply.
inline bool fixed_running_duty_valid(float duty) {
    return std::isfinite(duty) && duty > 0.0f && duty <= 1.0f;
}
inline float settled_duty(float request, bool rotating, float fixed_running) {
    return rotating && fixed_running_duty_valid(fixed_running) ? fixed_running : request;
}

inline uint32_t raw_duty(float request, float maximum) {
    return static_cast<uint32_t>(limited_duty(request, maximum) * kLidarFullDutyRaw + 0.5f);
}

// A full LEDC period is constant HIGH, so counting 10 kHz edges is incorrect.
enum class PwmOutputMode : uint8_t { Off, Partial, Full };
constexpr uint32_t kPartialFeedbackGraceMs = 500;
inline PwmOutputMode pwm_output_mode(uint32_t raw) {
    return raw == 0 ? PwmOutputMode::Off :
           raw >= kLidarFullDutyRaw ? PwmOutputMode::Full : PwmOutputMode::Partial;
}
inline bool feedback_window_pending(uint32_t raw, bool frequency_valid,
                                    uint32_t unverified_partial_ms) {
    return pwm_output_mode(raw) == PwmOutputMode::Partial &&
           !frequency_valid && unverified_partial_ms < kPartialFeedbackGraceMs;
}
inline uint32_t accumulate_unverified_partial_ms(uint32_t accumulated_ms,
                                                uint32_t segment_ms) {
    if (accumulated_ms >= kPartialFeedbackGraceMs ||
        segment_ms >= kPartialFeedbackGraceMs - accumulated_ms)
        return kPartialFeedbackGraceMs;
    return accumulated_ms + segment_ms;
}
inline bool feedback_electrical_healthy(uint32_t raw, bool positive_high) {
    return raw <= kLidarFullDutyRaw &&
           (raw != kLidarFullDutyRaw || positive_high);
}
inline bool feedback_healthy(uint32_t raw, float hz, bool positive_high,
                             bool frequency_valid = true) {
    if (!feedback_electrical_healthy(raw, positive_high)) return false;
    if (raw == kLidarFullDutyRaw) return true;
    return raw == 0 || (frequency_valid && std::isfinite(hz) && hz >= 9000 && hz <= 11000);
}

class Policy {
public:
    explicit Policy(float maximum) : maximum_(maximum) {}
    bool start(uint32_t now, bool hardware_ready, bool diagnostic,
               uint32_t heartbeat_timeout_ms = kHostHeartbeatTimeoutMs,
               const char* heartbeat_reason = "host_heartbeat_timeout") {
        if (!duty_limit_valid(maximum_)) { stop("motor_power_unverified"); return false; }
        if (!hardware_ready || diagnostic) { stop("hardware_interlock"); return false; }
        active_ = true;
        heartbeat_timeout_ms_ = heartbeat_timeout_ms;
        heartbeat_reason_ = heartbeat_reason;
        started_ = heartbeat_ = now;
        have_packet_ = false;
        reset_overspeed();
        reason_ = "none";
        return true;
    }
    void heartbeat(uint32_t now) { heartbeat_ = now; }
    void packet(uint32_t now) { have_packet_ = true; last_packet_ = now; }
    void packet(uint32_t now, float scan_hz) {
        if (!active_ || !positive_scan_speed_hz(scan_hz)) return;
        packet(now);
        if (scan_hz <= kLidarOverspeedHz) {
            reset_overspeed();
            return;
        }
        if (overspeed_samples_ == 0) overspeed_started_ = now;
        if (overspeed_samples_ < kLidarOverspeedMinimumSamples)
            ++overspeed_samples_;
        if (overspeed_samples_ >= kLidarOverspeedMinimumSamples &&
            now - overspeed_started_ >= kLidarOverspeedDwellMs) {
            stop("overspeed");
        }
    }
    void stop(const char* reason) {
        active_ = false;
        reset_overspeed();
        reason_ = reason;
    }
    void check(uint32_t now, bool healthy, float hz, float target) {
        if (!active_) return;
        if (!healthy) { stop("hardware_interlock"); return; }
        if (now - heartbeat_ >= heartbeat_timeout_ms_) { stop(heartbeat_reason_); return; }
        switch (bench::evaluateStop(true, have_packet_, now, started_, last_packet_, hz, target)) {
            case bench::StopReason::StartupTimeout: stop("startup_timeout"); break;
            case bench::StopReason::FeedbackLost: stop("packet_timeout"); break;
            case bench::StopReason::SpeedNotReached: stop("target_speed_not_reached"); break;
            default: break;
        }
    }
    bool active() const { return active_; }
    bool rotating() const { return active_ && have_packet_; }
    const char* reason() const { return reason_; }
private:
    void reset_overspeed() {
        overspeed_samples_ = 0;
        overspeed_started_ = 0;
    }

    float maximum_;
    bool active_ = false;
    bool have_packet_ = false;
    uint8_t overspeed_samples_ = 0;
    uint32_t started_ = 0, heartbeat_ = 0, last_packet_ = 0;
    uint32_t overspeed_started_ = 0;
    const char* reason_ = "boot_stop";
    uint32_t heartbeat_timeout_ms_ = kHostHeartbeatTimeoutMs;
    const char* heartbeat_reason_ = "host_heartbeat_timeout";
};
}  // namespace lidar
