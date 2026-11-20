#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "mecanum/mecanum.h"

// ============================================================================
// Encoder + gyro odometry
// ============================================================================
//
// The only encoder-equipped wheels on the ORC vehicle are E1 (rear-left) and
// E2 (rear-right).  With the mecanum convention used by mecanum.h:
//
//   v_E1 = vx + vy - (Lx + Ly) * wz
//   v_E2 = vx - vy + (Lx + Ly) * wz
//
// Therefore the two measured rear wheels and the gyro provide both translation
// components:
//
//   vx = (v_E1 + v_E2) / 2
//   vy = (v_E1 - v_E2) / 2 + (Lx + Ly) * wz
//
// No Arduino or hardware-driver header is used here.  The native tests and the
// firmware use the same cumulative-tick, polarity, calibration and integration
// code.

struct Pose {
    float x = 0.0f;       // [m] world-frame x
    float y = 0.0f;       // [m] world-frame y
    float theta = 0.0f;   // [rad] yaw, wrapped to [-pi, pi]
};
struct OdometryCalibration {
    float wheel_base_x_m = 0.0f;       // Lx, half front-to-rear distance
    float wheel_base_y_m = 0.0f;       // Ly, half left-to-right distance
    float wheel_radius_m = 0.0f;
    float ticks_per_wheel_rev = 0.0f;

    // Canonical positive direction is the positive wheel velocity used by the
    // mecanum equations.  Zero means polarity has not been measured.
    int8_t rear_left_encoder_polarity = 0;   // E1: -1 or +1
    int8_t rear_right_encoder_polarity = 0;  // E2: -1 or +1

    // Sensor-frame gyro z is converted to canonical CCW-positive wz by this
    // polarity after subtracting the measured sensor-frame bias.
    int8_t gyro_z_polarity = 0;       // -1 or +1
    float gyro_z_bias_radps = 0.0f;   // sensor-frame bias, [rad/s]
    bool gyro_z_bias_valid = false;

    // Plausibility guards, not calibration values.  They must be explicit and
    // positive so a missing guard cannot silently make an outlier unbounded.
    float max_wheel_velocity_mps = 0.0f;
    float max_gyro_z_radps = 0.0f;

    // Standstill gyro handling (both rear encoders unchanged for a while):
    // re-estimate the sensor-frame bias and hold yaw. Off unless enabled.
    bool standstill_gyro_correction = false;

    bool is_valid() const {
        return std::isfinite(wheel_base_x_m) && wheel_base_x_m > 0.0f &&
               std::isfinite(wheel_base_y_m) && wheel_base_y_m > 0.0f &&
               std::isfinite(wheel_radius_m) && wheel_radius_m > 0.0f &&
               std::isfinite(ticks_per_wheel_rev) && ticks_per_wheel_rev > 0.0f &&
               (rear_left_encoder_polarity == -1 ||
                rear_left_encoder_polarity == 1) &&
               (rear_right_encoder_polarity == -1 ||
                rear_right_encoder_polarity == 1) &&
               (gyro_z_polarity == -1 || gyro_z_polarity == 1) &&
               gyro_z_bias_valid && std::isfinite(gyro_z_bias_radps) &&
               std::isfinite(max_wheel_velocity_mps) &&
               max_wheel_velocity_mps > 0.0f &&
               std::isfinite(max_gyro_z_radps) && max_gyro_z_radps > 0.0f;
    }
};

enum class OdometryStatus : uint8_t {
    kCalibrationMissing = 0,
    kBaselinePending,
    kReady,
    kInvalidSample,
    kOutlier,
};

inline const char* odometry_status_name(OdometryStatus status) {
    switch (status) {
        case OdometryStatus::kCalibrationMissing: return "calibration-missing";
        case OdometryStatus::kBaselinePending: return "baseline-pending";
        case OdometryStatus::kReady: return "ready";
        case OdometryStatus::kInvalidSample: return "invalid-sample";
        case OdometryStatus::kOutlier: return "outlier";
    }
    return "unknown";
}

struct OdometryTelemetry {
    OdometryStatus status = OdometryStatus::kCalibrationMissing;
    bool valid = false;
    bool outlier = false;

    int32_t raw_e1_ticks = 0;
    int32_t raw_e2_ticks = 0;
    int64_t raw_delta_e1_ticks = 0;
    int64_t raw_delta_e2_ticks = 0;
    // Polarity-corrected deltas.  These remain zero until the corresponding
    // polarity calibration is valid; raw_delta_* is always available for the
    // diagnostic ticks/revolution workflow.
    int64_t delta_e1_ticks = 0;
    int64_t delta_e2_ticks = 0;

    float rear_left_velocity_mps = 0.0f;
    float rear_right_velocity_mps = 0.0f;
    float gyro_z_sensor_radps = 0.0f;
    float gyro_z_radps = 0.0f;
    bool gyro_sample_valid = false;

    TwistCmd body_velocity{0.0f, 0.0f, 0.0f};
    Pose pose{};
};

// Return a signed cumulative-counter delta while handling one 32-bit wrap.
// The physical sample interval must be short enough that the true delta is
// within the signed 32-bit range; that is the normal contract of a counter.
inline int32_t wrapped_tick_delta(int32_t current, int32_t previous) {
    int64_t delta = static_cast<int64_t>(
        static_cast<uint32_t>(current) - static_cast<uint32_t>(previous));
    if (delta > static_cast<int64_t>(INT32_MAX)) {
        delta -= (static_cast<int64_t>(UINT32_MAX) + 1);
    }
    return static_cast<int32_t>(delta);
}

class Odometry {
public:
    explicit Odometry(const OdometryCalibration& calibration)
        : calibration_(calibration),
          status_(calibration_.is_valid() ? OdometryStatus::kBaselinePending
                                          : OdometryStatus::kCalibrationMissing) {
        telemetry_.status = status_;
        gyro_bias_estimate_ = calibration_.gyro_z_bias_radps;
    }

    // Retain a convenient synthetic-velocity constructor for formula tests.
    // Real firmware constructs Odometry with the full calibration object, so
    // unknown hardware polarity/bias can never silently become ready there.
    Odometry(float wheel_base_x_m, float wheel_base_y_m, float wheel_radius_m,
             float ticks_per_wheel_rev)
        : Odometry(OdometryCalibration{wheel_base_x_m, wheel_base_y_m,
                                       wheel_radius_m, ticks_per_wheel_rev,
                                       1, 1, 1, 0.0f, true, 3.0f, 8.0f}) {}

    bool calibration_valid() const { return calibration_.is_valid(); }
    bool is_ready() const { return telemetry_.valid; }
    OdometryStatus status() const { return status_; }
    const OdometryCalibration& calibration() const { return calibration_; }

    void invalidate_sample() {
        telemetry_.valid = false;
        telemetry_.outlier = false;
        telemetry_.raw_delta_e1_ticks = 0;
        telemetry_.raw_delta_e2_ticks = 0;
        telemetry_.delta_e1_ticks = 0;
        telemetry_.delta_e2_ticks = 0;
        has_tick_baseline_ = false;
        set_status(calibration_.is_valid() ? OdometryStatus::kInvalidSample
                                           : OdometryStatus::kCalibrationMissing);
    }

    // Consume raw cumulative E1/E2 ticks.  The first sample establishes a
    // baseline and intentionally produces no motion estimate. Raw deltas are
    // still tracked while calibration is missing so diagnostic mode can
    // measure ticks/revolution without claiming valid odometry.
    bool update_from_ticks(int32_t raw_e1_ticks, int32_t raw_e2_ticks,
                           float gyro_z_sensor_radps, float dt,
                           bool gyro_sample_valid = true) {
        telemetry_.raw_e1_ticks = raw_e1_ticks;
        telemetry_.raw_e2_ticks = raw_e2_ticks;
        telemetry_.gyro_z_sensor_radps = gyro_z_sensor_radps;
        telemetry_.gyro_sample_valid = gyro_sample_valid;
        telemetry_.valid = false;
        telemetry_.outlier = false;

        if (!has_tick_baseline_) {
            previous_e1_ticks_ = raw_e1_ticks;
            previous_e2_ticks_ = raw_e2_ticks;
            has_tick_baseline_ = true;
            telemetry_.raw_delta_e1_ticks = 0;
            telemetry_.raw_delta_e2_ticks = 0;
            telemetry_.delta_e1_ticks = 0;
            telemetry_.delta_e2_ticks = 0;
            set_status(calibration_.is_valid() ? OdometryStatus::kBaselinePending
                                                : OdometryStatus::kCalibrationMissing);
            return false;
        }

        const int64_t raw_delta_e1 =
            wrapped_tick_delta(raw_e1_ticks, previous_e1_ticks_);
        const int64_t raw_delta_e2 =
            wrapped_tick_delta(raw_e2_ticks, previous_e2_ticks_);
        previous_e1_ticks_ = raw_e1_ticks;
        previous_e2_ticks_ = raw_e2_ticks;

        telemetry_.raw_delta_e1_ticks = raw_delta_e1;
        telemetry_.raw_delta_e2_ticks = raw_delta_e2;

        if (!calibration_.is_valid()) {
            telemetry_.delta_e1_ticks = 0;
            telemetry_.delta_e2_ticks = 0;
            set_status(OdometryStatus::kCalibrationMissing);
            return false;
        }

        telemetry_.delta_e1_ticks =
            apply_polarity(raw_delta_e1, calibration_.rear_left_encoder_polarity);
        telemetry_.delta_e2_ticks =
            apply_polarity(raw_delta_e2, calibration_.rear_right_encoder_polarity);

        if (dt <= 0.0f || !std::isfinite(dt) ||
            !gyro_sample_valid || !std::isfinite(gyro_z_sensor_radps)) {
            set_status(OdometryStatus::kInvalidSample);
            return false;
        }

        const float metres_per_tick =
            (2.0f * kPi * calibration_.wheel_radius_m) /
            calibration_.ticks_per_wheel_rev;
        const float rear_left_velocity =
            static_cast<float>(telemetry_.delta_e1_ticks) * metres_per_tick / dt;
        const float rear_right_velocity =
            static_cast<float>(telemetry_.delta_e2_ticks) * metres_per_tick / dt;
        const bool stationary =
            track_standstill(raw_delta_e1, raw_delta_e2, gyro_z_sensor_radps);
        const float bias = calibration_.standstill_gyro_correction
            ? gyro_bias_estimate_ : calibration_.gyro_z_bias_radps;
        // Zero-velocity update: a stationary robot does not turn.
        const float corrected_gyro = stationary ? 0.0f :
            (gyro_z_sensor_radps - bias) *
            static_cast<float>(calibration_.gyro_z_polarity);

        if (std::fabs(rear_left_velocity) > calibration_.max_wheel_velocity_mps ||
            std::fabs(rear_right_velocity) > calibration_.max_wheel_velocity_mps ||
            std::fabs(corrected_gyro) > calibration_.max_gyro_z_radps) {
            telemetry_.rear_left_velocity_mps = rear_left_velocity;
            telemetry_.rear_right_velocity_mps = rear_right_velocity;
            telemetry_.gyro_z_radps = corrected_gyro;
            telemetry_.outlier = true;
            set_status(OdometryStatus::kOutlier);
            return false;
        }

        telemetry_.rear_left_velocity_mps = rear_left_velocity;
        telemetry_.rear_right_velocity_mps = rear_right_velocity;
        telemetry_.gyro_z_radps = corrected_gyro;

        const float half_sum = calibration_.wheel_base_x_m +
                               calibration_.wheel_base_y_m;
        const float vx = (rear_left_velocity + rear_right_velocity) / 2.0f;
        const float vy = (rear_left_velocity - rear_right_velocity) / 2.0f +
                         half_sum * corrected_gyro;
        integrate(vx, vy, corrected_gyro, dt);
        telemetry_.body_velocity = {vx, vy, corrected_gyro};
        telemetry_.pose = pose_;
        telemetry_.valid = true;
        set_status(OdometryStatus::kReady);
        return true;
    }

    // Synthetic velocity path used by native tests and by future sensor
    // backends.  Arguments are canonical rear-left/rear-right wheel velocities
    // in m/s, followed by canonical CCW-positive gyro z in rad/s.
    bool update(float rear_left_velocity_mps, float rear_right_velocity_mps,
                float gyro_z_radps, float dt) {
        // Every sample starts invalid.  In particular, an outlier must not
        // leave the previous successful sample marked as current/valid.
        telemetry_.valid = false;
        telemetry_.outlier = false;

        if (!calibration_.is_valid() || dt <= 0.0f || !std::isfinite(dt) ||
            !std::isfinite(rear_left_velocity_mps) ||
            !std::isfinite(rear_right_velocity_mps) ||
            !std::isfinite(gyro_z_radps)) {
            if (!calibration_.is_valid()) {
                set_status(OdometryStatus::kCalibrationMissing);
            } else {
                set_status(OdometryStatus::kInvalidSample);
            }
            return false;
        }

        telemetry_.rear_left_velocity_mps = rear_left_velocity_mps;
        telemetry_.rear_right_velocity_mps = rear_right_velocity_mps;
        telemetry_.gyro_z_sensor_radps = gyro_z_radps;
        telemetry_.gyro_z_radps = gyro_z_radps;
        telemetry_.gyro_sample_valid = true;

        const float half_sum = calibration_.wheel_base_x_m +
                               calibration_.wheel_base_y_m;
        const float vx = (rear_left_velocity_mps + rear_right_velocity_mps) / 2.0f;
        const float vy = (rear_left_velocity_mps - rear_right_velocity_mps) / 2.0f +
                         half_sum * gyro_z_radps;
        if (std::fabs(rear_left_velocity_mps) > calibration_.max_wheel_velocity_mps ||
            std::fabs(rear_right_velocity_mps) > calibration_.max_wheel_velocity_mps ||
            std::fabs(gyro_z_radps) > calibration_.max_gyro_z_radps) {
            telemetry_.outlier = true;
            set_status(OdometryStatus::kOutlier);
            return false;
        }
        integrate(vx, vy, gyro_z_radps, dt);
        telemetry_.body_velocity = {vx, vy, gyro_z_radps};
        telemetry_.pose = pose_;
        telemetry_.valid = true;
        set_status(OdometryStatus::kReady);
        return true;
    }

    // Establish a fresh cumulative-tick baseline after an intentional driver
    // counter reset.  No pose or velocity is changed by this operation.
    void reset_tick_baseline(int32_t raw_e1_ticks, int32_t raw_e2_ticks) {
        previous_e1_ticks_ = raw_e1_ticks;
        previous_e2_ticks_ = raw_e2_ticks;
        has_tick_baseline_ = true;
        telemetry_.raw_e1_ticks = raw_e1_ticks;
        telemetry_.raw_e2_ticks = raw_e2_ticks;
        telemetry_.raw_delta_e1_ticks = 0;
        telemetry_.raw_delta_e2_ticks = 0;
        telemetry_.delta_e1_ticks = 0;
        telemetry_.delta_e2_ticks = 0;
        telemetry_.valid = false;
        telemetry_.outlier = false;
        set_status(calibration_.is_valid() ? OdometryStatus::kBaselinePending
                                            : OdometryStatus::kCalibrationMissing);
    }

    void clear_tick_baseline() {
        has_tick_baseline_ = false;
        telemetry_.valid = false;
        set_status(calibration_.is_valid() ? OdometryStatus::kBaselinePending
                                            : OdometryStatus::kCalibrationMissing);
    }

    const Pose& get_pose() const { return pose_; }
    float gyro_bias_estimate() const { return gyro_bias_estimate_; }
    const TwistCmd& get_velocity() const { return telemetry_.body_velocity; }
    const OdometryTelemetry& telemetry() const { return telemetry_; }

    void reset(float x = 0.0f, float y = 0.0f, float theta = 0.0f) {
        pose_ = {x, y, wrap_theta(theta)};
        telemetry_.pose = pose_;
    }

private:
    static constexpr float kPi = 3.14159265358979323846f;

    static int64_t apply_polarity(int64_t delta, int8_t polarity) {
        return polarity < 0 ? -delta : delta;
    }

    static float wrap_theta(float theta) {
        while (theta > kPi) theta -= 2.0f * kPi;
        while (theta < -kPi) theta += 2.0f * kPi;
        return theta;
    }

    void integrate(float vx, float vy, float wz, float dt) {
        // Midpoint integration reduces the artificial lateral/forward error
        // during simultaneous translation and rotation at the 50 Hz loop rate.
        const float theta_mid = pose_.theta + 0.5f * wz * dt;
        const float cos_theta = std::cos(theta_mid);
        const float sin_theta = std::sin(theta_mid);
        pose_.x += (vx * cos_theta - vy * sin_theta) * dt;
        pose_.y += (vx * sin_theta + vy * cos_theta) * dt;
        pose_.theta = wrap_theta(pose_.theta + wz * dt);
    }

    void set_status(OdometryStatus status) {
        status_ = status;
        telemetry_.status = status;
    }

    // Encoder-still samples before the robot counts as stationary (0.5 s at 50 Hz).
    static constexpr int kStandstillSamples = 25;
    // Low-pass gain per stationary sample: ~2 s time constant at 50 Hz.
    static constexpr float kBiasGain = 0.01f;
    // The estimate may drift at most this far from the calibrated bias, and a
    // sample this far from the estimate is real motion, not bias.
    static constexpr float kBiasLimitRadps = 0.05f;

    // Returns true while the robot is stationary; updates the bias estimate.
    bool track_standstill(int64_t raw_delta_e1, int64_t raw_delta_e2, float gyro_sensor) {
        if (!calibration_.standstill_gyro_correction) return false;
        if (raw_delta_e1 != 0 || raw_delta_e2 != 0) {
            still_samples_ = 0;
            return false;
        }
        if (still_samples_ < kStandstillSamples) {
            ++still_samples_;
            return false;
        }
        if (std::fabs(gyro_sensor - gyro_bias_estimate_) < kBiasLimitRadps) {
            const float base = calibration_.gyro_z_bias_radps;
            gyro_bias_estimate_ = std::clamp(
                gyro_bias_estimate_ + kBiasGain * (gyro_sensor - gyro_bias_estimate_),
                base - kBiasLimitRadps, base + kBiasLimitRadps);
        }
        return true;
    }

    OdometryCalibration calibration_;
    float gyro_bias_estimate_ = 0.0f;
    int still_samples_ = 0;
    Pose pose_{};
    OdometryTelemetry telemetry_{};
    OdometryStatus status_ = OdometryStatus::kCalibrationMissing;
    int32_t previous_e1_ticks_ = 0;
    int32_t previous_e2_ticks_ = 0;
    bool has_tick_baseline_ = false;
};
