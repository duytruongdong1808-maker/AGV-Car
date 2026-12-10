#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "control_loop/ps4_link.h"
#include "hardware_map.h"
#include "mecanum/mecanum.h"

enum class RemoteReason : uint8_t {
    None = 0, Boot = 1, NotArmed = 2, LeaseStop = 3, LeaseDisarm = 4,
    Ps4Takeover = 5, OperatorStop = 6, SessionReplaced = 7, Interlock = 8,
    InvalidCommand = 9, Ps4EStop = 10, OdomFault = 11,
    BatteryLow = 12, ProximityStop = 13, ControlSourceChanged = 14,
    ControlSourceRejected = 15
};

enum class ControlSource : uint8_t { Rviz = 0, Ps4 = 1 };

struct RemoteStatus {
    uint32_t session = 0;
    uint16_t age_ms = UINT16_MAX;
    RemoteReason reason = RemoteReason::Boot;
    bool armed = false;
    bool motion_enabled = false;
    bool auto_locked = false;
    ControlSource selected_source = ControlSource::Rviz;
};

struct RemoteCommand {
    uint32_t seq = 0;  // Valid session commands start at sequence 2.
    uint64_t received_ms = 0;
    TwistCmd twist{};
    uint64_t first_ms = 0;  // First CMD coalesced into this update.
    bool auto_mode = false;
    // Autonomous motion outside Auto (return home): require healthy odometry
    // without locking the PS4 out.
    bool odom_required = false;

    RemoteCommand() = default;
    RemoteCommand(uint32_t sequence, uint64_t ms, TwistCmd command, bool auto_requested = false,
                  bool odometry_required = false)
        : seq(sequence), received_ms(ms), twist(command), first_ms(ms), auto_mode(auto_requested),
          odom_required(odometry_required) {}
};

struct RemoteInput {
    uint32_t session = 0;
    bool replaced = false;
    bool invalid = false;
    bool stop = false;
    bool arm = false;
    uint64_t arm_ms = 0;
    RemoteCommand before_arm{};
    RemoteCommand latest{};
    bool set_source = false;
    ControlSource source = ControlSource::Rviz;
    // True when commands coalesced in one mailbox drain included a zero,
    // non-Auto mode, or a target outside the start-assist envelope.
    bool startup_assist_interrupted = false;
};

class RemoteLease {
public:
    const RemoteStatus& status() const { return status_; }
    const TwistCmd& output() const { return output_; }
    // The latest commanded twist (before acceleration limits).
    const TwistCmd& target() const { return last_.twist; }

    // Stop this cycle's remote motion but keep the lease armed, so the sender
    // may command a different direction next cycle.
    void hold(RemoteReason why) {
        status_.motion_enabled = false;
        status_.reason = why;
        output_ = {};
    }

    void disarm(RemoteReason why) {
        if (why == RemoteReason::Interlock || why == RemoteReason::OdomFault) {
            interlock_since_drain_ = true;
        }
        status_.reason = why;
        status_.armed = status_.motion_enabled = status_.auto_locked = false;
        output_ = {};
    }

    bool lease_gap_stopped() const { return lease_gap_stopped_; }

    // Recheck expiry immediately before actuation because a control cycle may
    // spend enough time in selection or guards to cross the lease boundary.
    bool refresh_lease_expiry(uint64_t now) {
        const uint64_t age = last_.seq ? now - last_.received_ms : UINT16_MAX;
        status_.age_ms = last_.seq ? std::min<uint64_t>(age, UINT16_MAX - 1)
                                   : UINT16_MAX;
        if (!status_.armed) return false;
        if (age >= orc_profile::kRemoteLeaseDisarmMs) {
            disarm(RemoteReason::LeaseDisarm);
            return true;
        }
        if (age >= orc_profile::kRemoteLeaseStopMs) {
            status_.motion_enabled = false;
            status_.auto_locked = false;
            status_.reason = RemoteReason::LeaseStop;
            output_ = {};
            return true;
        }
        return false;
    }

    void update(const RemoteInput& in, uint64_t now, bool healthy,
                bool ps4_active, uint64_t ps4_packet_ms, bool ps4_estop = false,
                bool odom_ok = true, bool battery_autonomous_ok = true,
                bool battery_ok = true) {
        using namespace orc_profile;
        lease_gap_stopped_ = false;
        const float dt = std::min<uint64_t>(now - last_tick_ms_,
            1000 / kControlLoopFrequencyHz) * 0.001f;
        last_tick_ms_ = now;
        status_.auto_locked = false;
        bool source_changed = false;
        if (in.set_source) {
            if (status_.armed || status_.motion_enabled || ps4_active || output_.vx != 0 ||
                output_.vy != 0 || output_.wz != 0) {
                disarm(RemoteReason::ControlSourceRejected);
            } else if (status_.selected_source != in.source) {
                status_.selected_source = in.source;
                source_changed = true;
                disarm(RemoteReason::ControlSourceChanged);
            }
        }
        if (ps4_active) {
            have_ps4_ = true;
            last_ps4_ms_ = ps4_packet_ms;
        }
        if (in.replaced) {
            status_.session = in.session;
            last_ = {};
            disarm(RemoteReason::SessionReplaced);
        }
        // An ARM queued after the last drain may precede a late motor,
        // deadline, watchdog or odometry fault. Require a new request after recovery.
        const bool may_arm = !source_changed && !in.set_source && !interlock_since_drain_;
        interlock_since_drain_ = false;
        accept(in.before_arm);
        if (in.arm && may_arm && !status_.armed) {
            if (have_ps4_ && (in.arm_ms < last_ps4_ms_ ||
                in.arm_ms - last_ps4_ms_ < Ps4PacketFreshness::kGraceUs / 1000)) {
                disarm(RemoteReason::Ps4Takeover);
            } else if (!battery_ok) {
                disarm(RemoteReason::BatteryLow);
            } else if (status_.session && last_.seq && in.arm_ms >= last_.received_ms &&
                       now - last_.received_ms <= kRemoteLeaseStopMs &&
                       last_.twist.vx == 0 && last_.twist.vy == 0 && last_.twist.wz == 0) {
                status_.armed = true;
            } else {
                disarm(RemoteReason::NotArmed);
            }
        }
        accept(in.latest);
        const uint64_t age = now - last_.received_ms;
        status_.age_ms = last_.seq ? std::min<uint64_t>(age, UINT16_MAX - 1) : UINT16_MAX;
        const bool auto_requested = status_.armed && last_.auto_mode && age < kRemoteLeaseStopMs;
        const bool odom_requested = auto_requested ||
            (status_.armed && last_.odom_required && age < kRemoteLeaseStopMs);

        if (!healthy) disarm(RemoteReason::Interlock);
        else if (in.stop) disarm(RemoteReason::OperatorStop);
        else if (in.invalid) disarm(RemoteReason::InvalidCommand);
        else if (in.replaced) disarm(RemoteReason::SessionReplaced);
        else if (status_.selected_source == ControlSource::Ps4)
            disarm(RemoteReason::ControlSourceChanged);
        else if (status_.armed && !battery_ok) disarm(RemoteReason::BatteryLow);
        else if (status_.armed) {
            if (age >= kRemoteLeaseDisarmMs) disarm(RemoteReason::LeaseDisarm);
            else if (age >= kRemoteLeaseStopMs) {
                status_.motion_enabled = false;
                status_.reason = RemoteReason::LeaseStop;
                output_ = {};
            } else if (auto_requested && ps4_estop) {
                disarm(RemoteReason::Ps4EStop);
            } else if (odom_requested && !odom_ok) {
                disarm(RemoteReason::OdomFault);
            } else if (odom_requested && !battery_autonomous_ok) {
                disarm(RemoteReason::BatteryLow);
            } else {
                status_.motion_enabled = true;
                status_.auto_locked = auto_requested;
                status_.reason = RemoteReason::None;
                limit(last_.twist, dt);
            }
        }
    }

private:
    void accept(const RemoteCommand& cmd) {
        if (!cmd.seq) return;
        if (status_.armed && last_.seq) {
            const uint64_t gap = cmd.first_ms - last_.received_ms;
            if (gap >= orc_profile::kRemoteLeaseStopMs) {
                lease_gap_stopped_ = true;
                if (gap >= orc_profile::kRemoteLeaseDisarmMs)
                    disarm(RemoteReason::LeaseDisarm);
                else
                    output_ = {};
            }
        }
        last_ = cmd;
    }

    void limit(const TwistCmd& target, float dt) {
        using namespace orc_profile;
        // Drop velocity perpendicular to the new heading immediately. Only
        // the component already travelling in that direction carries over.
        const double norm = std::hypot(double(target.vx), double(target.vy));
        if (norm > 0) {
            const double x = target.vx / norm, y = target.vy / norm;
            const double along = std::max(0.0, output_.vx * x + output_.vy * y);
            const double speed = std::min({norm, double(kRemoteMaxLinearMps),
                                          along + kRemoteMaxLinearAccelMps2 * dt});
            output_.vx = x * speed;
            output_.vy = y * speed;
        } else {
            output_.vx = output_.vy = 0;
        }
        const float along = std::signbit(target.wz) == std::signbit(output_.wz)
            ? std::fabs(output_.wz) : 0.0f;
        output_.wz = std::copysign(std::min({std::fabs(target.wz), kRemoteMaxYawRadps,
                                            along + kRemoteMaxYawAccelRadps2 * dt}), target.wz);
    }

    RemoteStatus status_{};
    RemoteCommand last_{};
    TwistCmd output_{};
    uint64_t last_tick_ms_ = 0;
    uint64_t last_ps4_ms_ = 0;
    bool have_ps4_ = false;
    bool interlock_since_drain_ = false;
    bool lease_gap_stopped_ = false;
};
