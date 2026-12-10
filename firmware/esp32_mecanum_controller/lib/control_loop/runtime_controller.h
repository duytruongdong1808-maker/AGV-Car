#pragma once

#include <algorithm>
#include <cmath>

#include "control_loop/ps4_link.h"
#include "control_loop/encoder_start_assist.h"
#include "hardware_map.h"
#include "control_loop/runtime_policy.h"
#include "app/runtime_sample.h"
#include "app/telemetry.h"
#include "teleop/conveyor_control.h"
#include "control_loop/battery_guard.h"
#include "lidar/proximity_guard.h"

using ControlClock = uint32_t (*)();

struct ControlCycleInput {
    uint32_t started_us;
    uint32_t now_us;
    const OrcHardwareSample& sample;
    const OrcHardwareStatus& hardware;
    bool control_watchdog_ready;
    bool wake_late = false;
    ControlClock clock_us = nullptr;

    RemoteInput remote{};
    uint64_t (*clock_ms)() = nullptr;
    // Newest LiDAR proximity points; nullptr when the LiDAR task has none.
    const proximity::Scan* proximity = nullptr;

    uint32_t current_us() const { return clock_us != nullptr ? clock_us() : now_us; }
};

struct ControlCycleEnd {
    uint32_t now_us;
    uint32_t skipped_periods = 0;
    bool motor_io_faulted = false;
    ControlClock clock_us = nullptr;

    uint32_t current_us() const { return clock_us != nullptr ? clock_us() : now_us; }
};

// One host-testable control cycle. The caller owns hardware sampling and
// scheduling; this controller owns arbitration, stop policy and snapshots.
class RuntimeController {
public:
    static constexpr uint32_t kPeriodUs =
        1000000u / orc_profile::kControlLoopFrequencyHz;

    RuntimeController(IMotors& motors, IConveyor& conveyor,
                      ControlLoop& control, Odometry& odometry,
                      Ps4Mapper& mapper, bool calibration_ready, bool diagnostic,
                      bool encoder_start_assist_enabled =
                          orc_profile::kEncoderStartAssistEnabled)
        : motors_(motors), conveyor_(conveyor), control_(control),
          odometry_(odometry), mapper_(mapper),
          conveyor_control_(conveyor, mapper),
          encoder_start_assist_(encoder_start_assist_enabled),
          calibration_ready_(calibration_ready), diagnostic_(diagnostic) {}

    void begin(uint32_t now_us) { heartbeat_.feed(now_us); }

    void step(const ControlCycleInput& input) {
        begin_cycle(input);
        update_odometry(input.sample);
        const uint32_t command_us = input.current_us();
        recheck_command_health(input.sample, command_us);
        select_command(input, command_us);
        const uint32_t actuation_us = input.current_us();
        recheck_command_health(input.sample, actuation_us);
        if (!health_.control_deadline_ok ||
            (!health_.ps4_connected && !remote_.status().motion_enabled)) {
            control_.set_agent_connected(false);
        }
        update_actuators(input, actuation_us);
        refresh_snapshot(input.current_us());
    }

    // External adapter faults are reconciled here, once, before measuring
    // completion. New faults during an overrun stop use the same stop policy.
    void finish(const ControlCycleEnd& end) {
        if (end.motor_io_faulted && !motor_faulted_) handle_motor_failure();
        uint32_t now_us = end.current_us();
        if (!health_.control_deadline_ok || now_us - cycle_started_us_ >= kPeriodUs ||
            end.skipped_periods != 0) {
            health_.control_deadline_ok = false;
            if (!deadline_counted_) {
                ++deadline_misses_;
                deadline_counted_ = true;
            }
            if (!diagnostic_) request_stop(StopReason::kControlDeadlineMissed);
        }
        if (motor_faulted_) mark_motor_fault();
        now_us = end.current_us();
        const uint32_t elapsed = now_us - cycle_started_us_;
        if (elapsed > max_cycle_us_) max_cycle_us_ = elapsed;
        latest_.control_cycle_us = elapsed;
        latest_.control_max_cycle_us = max_cycle_us_;
        latest_.control_deadline_misses = deadline_misses_;
        refresh_snapshot(now_us);
    }

    void watchdog_failure(uint32_t now_us, ControlClock clock_us = nullptr) {
        health_.control_watchdog_ready = false;
        latest_.control_watchdog_ready = false;
        request_stop(StopReason::kAgentDisconnected);
        if (motor_faulted_) mark_motor_fault();
        refresh_snapshot(clock_us != nullptr ? clock_us() : now_us);
    }

    void set_sensor_baseline_time(uint32_t now_us) {
        last_sensor_us_ = now_us;
        have_sensor_time_ = true;
    }
    const TelemetrySnapshot& snapshot() const { return latest_; }

private:
    void begin_cycle(const ControlCycleInput& input) {
        cycle_started_us_ = input.started_us;
        wheel_stop_attempted_ = false;
        conveyor_stop_attempted_ = false;
        motor_faulted_ = false;
        deadline_counted_ = false;
        latest_ = TelemetrySnapshot{};
        latest_.stale = false;
        latest_.drive_calibration_ready = calibration_ready_;
        latest_.control_watchdog_ready = input.control_watchdog_ready;
        latest_.battery_v = input.sample.battery_v;
        last_hw_ = input.hardware;
        health_ = RuntimeHealth{};
        health_.heartbeat_alive = heartbeat_.alive(input.now_us);
        heartbeat_.feed(input.now_us);
        health_.control_deadline_ok = !input.wake_late &&
            input.now_us - input.started_us < kPeriodUs;
        health_.control_watchdog_ready = input.control_watchdog_ready;
        health_.motor_driver_ready = last_hw_.motor_driver_ready &&
                                     last_hw_.motor_driver_io_ok;
        health_.imu_ready = last_hw_.imu_ready;
        health_.ps4_connected = ps4_live(input.sample, input.now_us);
    }

    void update_odometry(const OrcHardwareSample& sample) {
        if (!sample.encoder_sample_valid) {
            odometry_.invalidate_sample();
        } else {
            const float dt = have_sensor_time_
                ? static_cast<float>(sample.encoder_sample_us - last_sensor_us_) /
                    1000000.0f : 0.0f;
            last_sensor_us_ = sample.encoder_sample_us;
            have_sensor_time_ = true;
            odometry_.update_from_ticks(sample.raw_e1_ticks, sample.raw_e2_ticks,
                                       sample.gyro_z_sensor_radps, dt,
                                       sample.gyro_sample_valid);
        }
        health_.odometry_degraded = !odometry_.is_ready();
        control_.set_measured_yaw_rate(odometry_.telemetry().gyro_z_radps,
                                       odometry_.is_ready());
    }

    bool outputs_safe() const {
        return health_.motor_driver_ready && health_.control_watchdog_ready &&
               health_.heartbeat_alive && health_.control_deadline_ok && !diagnostic_;
    }

    static bool ps4_live(const OrcHardwareSample& sample, uint32_t now_us) {
        return sample.gamepad_live &&
               now_us - sample.gamepad_packet_us <= Ps4PacketFreshness::kGraceUs;
    }

    void recheck_command_health(const OrcHardwareSample& sample, uint32_t now_us) {
        health_.control_deadline_ok = health_.control_deadline_ok &&
                                      now_us - cycle_started_us_ < kPeriodUs;
        health_.ps4_connected = ps4_live(sample, now_us);
    }

    void select_command(const ControlCycleInput& input, uint32_t now_us) {
        const auto& sample = input.sample;
        const uint64_t now_ms = input.clock_ms ? input.clock_ms() : now_us / 1000;
        // Track new scan sequences even while stopped, so an old retained scan
        // cannot look fresh again after the 32-bit micros() clock wraps.
        const bool scan_fresh = proximity_scan_fresh(input.proximity, now_us, now_ms);
        latest_.ps4_active = health_.ps4_connected && sample.gamepad.active();
        const bool cross_live = health_.ps4_connected && sample.gamepad_connected;
        const bool cross_edge = cross_live && sample.gamepad.cross && cross_released_;
        // A held button on connection/lock engagement is not a press edge.
        cross_released_ = cross_live && !sample.gamepad.cross;
        battery_.update(sample.battery_v, now_ms);
        remote_.update(input.remote, now_ms, outputs_safe() && calibration_ready_,
                       latest_.ps4_active, now_ms - (now_us - sample.gamepad_packet_us) / 1000,
                       cross_edge, health_.imu_ready && sample.gyro_sample_valid &&
                           !health_.odometry_degraded,
                       battery_.autonomous_ok(), battery_.remote_ok());
        if (cross_edge && remote_.status().selected_source == ControlSource::Ps4) {
            remote_.disarm(RemoteReason::Ps4EStop);
        }
        guard_proximity(input.proximity, now_us, now_ms);
        const bool force_stop = input.remote.stop || input.remote.invalid || input.remote.replaced ||
            (cross_edge && remote_.status().reason == RemoteReason::Ps4EStop) ||
            remote_.status().reason == RemoteReason::OdomFault;
        const bool ps4_stop_event = input.remote.stop || input.remote.invalid ||
            input.remote.replaced || remote_.status().reason == RemoteReason::OdomFault ||
            (cross_edge && remote_.status().reason == RemoteReason::Ps4EStop);
        if (ps4_stop_event) {
            ps4_recovery_pending_ = true;
            ps4_stop_packet_us_ = sample.gamepad_packet_us;
        } else if (ps4_recovery_pending_ && health_.ps4_connected &&
                   sample.gamepad_packet_us != ps4_stop_packet_us_ &&
                   !sample.gamepad.active() && !sample.gamepad.cross) {
            ps4_recovery_pending_ = false;
        }
        if (remote_.status().selected_source == ControlSource::Ps4 && !health_.ps4_connected) {
            ps4_source_recovery_pending_ = true;
        } else if (ps4_source_recovery_pending_ && health_.ps4_connected &&
                   !sample.gamepad.active() && !sample.gamepad.cross) {
            ps4_source_recovery_pending_ = false;
        }
        const bool ps4_live = outputs_safe() && calibration_ready_ && health_.ps4_connected &&
                              scan_fresh &&
                              remote_.status().selected_source == ControlSource::Ps4 &&
                              !force_stop && !ps4_recovery_pending_ &&
                              !ps4_source_recovery_pending_ &&
                              !remote_.status().auto_locked;
        latest_.ps4_drive_gate = describe_ps4_gate(input.proximity, force_stop, scan_fresh);
        control_.set_agent_connected(ps4_live || remote_.status().motion_enabled);
        if (remote_.status().motion_enabled) {
            latest_.teleop.twist = remote_.output();
            latest_.teleop.translation_speed_mps = std::hypot(remote_.output().vx, remote_.output().vy);
            latest_.teleop.yaw_radps = remote_.output().wz;
            control_.on_command(remote_.output(), now_us);
        } else if (ps4_live) {
            latest_.teleop = mapper_.map_with_details(
                sample.gamepad.leftX, sample.gamepad.leftY, sample.gamepad.rightX);
            if (proximity_scan_fresh(input.proximity, now_us, now_ms) &&
                proximity_guard_holds(input.proximity, now_us, now_ms,
                                      latest_.teleop.twist)) {
                latest_.teleop = {};
                latest_.ps4_drive_gate = Ps4DriveGate::kProximityHold;
            }
            control_.on_command(latest_.teleop.twist, sample.gamepad_packet_us);
        }
        suppress_conveyor_ = force_stop || ps4_recovery_pending_ ||
                             remote_.status().auto_locked;
    }

    Ps4DriveGate describe_ps4_gate(const proximity::Scan* scan, bool force_stop,
                                   bool scan_fresh) const {
        const auto& remote = remote_.status();
        if (remote.auto_locked) return Ps4DriveGate::kAutoLocked;
        if (remote.selected_source != ControlSource::Ps4) return Ps4DriveGate::kRvizSelected;
        if (!outputs_safe() || !calibration_ready_) return Ps4DriveGate::kHardwareInterlock;
        if (!health_.ps4_connected) {
            return last_hw_.ps4_receiver_ready ? Ps4DriveGate::kPacketNotFresh
                                               : Ps4DriveGate::kReceiverUnavailable;
        }
        if (force_stop) return Ps4DriveGate::kStopRequested;
        if (ps4_recovery_pending_ || ps4_source_recovery_pending_) {
            return Ps4DriveGate::kAwaitingNeutral;
        }
        if (!scan_fresh) {
            if (scan == nullptr || scan->seq == 0) return Ps4DriveGate::kScanMissing;
            if (scan->observed_rays == 0 && scan->count == 0) return Ps4DriveGate::kScanInvalid;
            return Ps4DriveGate::kScanStale;
        }
        return Ps4DriveGate::kAvailable;
    }

    bool proximity_scan_fresh(const proximity::Scan* scan, uint32_t now_us,
                              uint64_t now_ms) {
        if (scan == nullptr || scan->seq == 0 ||
            (scan->observed_rays == 0 && scan->count == 0)) return false;
        if (!have_proximity_scan_sequence_ || scan->seq != last_proximity_scan_sequence_) {
            have_proximity_scan_sequence_ = true;
            last_proximity_scan_sequence_ = scan->seq;
            last_proximity_scan_seen_ms_ = now_ms;
        }
        return now_us - scan->at_us <= kProximityFreshUs &&
               now_ms - last_proximity_scan_seen_ms_ <= kProximityFreshMs;
    }

    bool proximity_command_moving(const TwistCmd& command) const {
        return command.vx != 0.0f || command.vy != 0.0f || command.wz != 0.0f;
    }

    bool changed_direction(const TwistCmd& previous, const TwistCmd& current) const {
        const float previous_speed = std::hypot(previous.vx, previous.vy);
        const float current_speed = std::hypot(current.vx, current.vy);
        const bool previous_translates = previous_speed > kProximityTranslationThresholdMps;
        const bool current_translates = current_speed > kProximityTranslationThresholdMps;
        const bool previous_w = std::fabs(previous.wz) > kProximityRotationThresholdRadps;
        const bool current_w = std::fabs(current.wz) > kProximityRotationThresholdRadps;
        if (previous_translates && current_translates) {
            const float alignment = (previous.vx * current.vx + previous.vy * current.vy) /
                                    (previous_speed * current_speed);
            return alignment < kProximitySameHeadingCosine;
        }
        if (previous_translates != current_translates || previous_w != current_w) return true;
        return previous_w && current_w &&
               std::signbit(previous.wz) != std::signbit(current.wz);
    }

    void reset_proximity_hold() {
        proximity_hold_active_ = false;
        proximity_hold_scan_seq_ = 0;
        proximity_clear_scans_ = 0;
        proximity_hold_target_ = {};
    }

    bool proximity_guard_holds(const proximity::Scan* scan, uint32_t now_us,
                               uint64_t now_ms, const TwistCmd& command) {
        if (!proximity_command_moving(command)) return false;
        if (!proximity_scan_fresh(scan, now_us, now_ms)) {
            if (!proximity_hold_active_) {
                proximity_hold_active_ = true;
                proximity_hold_target_ = command;
                proximity_hold_scan_seq_ = scan != nullptr ? scan->seq : 0;
            }
            proximity_clear_scans_ = 0;
            return true;
        }
        if (proximity::blocks(*scan, command, proximity_geometry_)) {
            proximity_hold_active_ = true;
            proximity_hold_target_ = command;
            proximity_hold_scan_seq_ = scan->seq;
            proximity_clear_scans_ = 0;
            return true;
        }
        if (!proximity_hold_active_) return false;
        if (changed_direction(proximity_hold_target_, command)) {
            reset_proximity_hold();
            return false;
        }
        if (scan->seq != proximity_hold_scan_seq_) {
            proximity_hold_scan_seq_ = scan->seq;
            if (proximity_clear_scans_ < 2) ++proximity_clear_scans_;
        }
        if (proximity_clear_scans_ < 2) return true;
        reset_proximity_hold();
        return false;
    }

    // Remote motion needs fresh LiDAR. PS4 remains the Manual recovery path
    // when LiDAR is stale; fresh commands use the same directional guard.
    void guard_proximity(const proximity::Scan* scan, uint32_t now_us, uint64_t now_ms) {
        if (remote_.status().motion_enabled &&
            proximity_guard_holds(scan, now_us, now_ms, remote_.target())) {
            remote_.hold(RemoteReason::ProximityStop);
        }
    }

    static bool twist_is_zero(const TwistCmd& command) {
        return command.vx == 0.0f && command.vy == 0.0f && command.wz == 0.0f;
    }

    bool startup_boost_clearance_allowed(const ControlCycleInput& input,
                                        uint32_t now_us, uint64_t now_ms,
                                        const TwistCmd& target) {
        if (!proximity_scan_fresh(input.proximity, now_us, now_ms)) return false;
        TwistCmd boost_envelope = target;
        boost_envelope.vx = std::max(target.vx,
                                     orc_profile::kWheelDutyReferenceMps);
        return !proximity::blocks(*input.proximity, boost_envelope,
                                  proximity_geometry_);
    }

    EncoderStartAssistInput startup_assist_input(
        const ControlCycleInput& input, uint32_t now_us, uint64_t now_ms) {
        const RemoteStatus& status = remote_.status();
        const TwistCmd& target = remote_.target();
        const OdometryTelemetry& odometry = odometry_.telemetry();
        EncoderStartAssistInput assist_input;
        assist_input.now_us = now_us;
        assist_input.encoder_sample_us = input.sample.encoder_sample_us;
        assist_input.armed = status.armed;
        assist_input.auto_motion_allowed =
            outputs_safe() && calibration_ready_ &&
            !input.remote.stop && !input.remote.invalid && !input.remote.replaced &&
            status.selected_source == ControlSource::Rviz && status.armed &&
            status.auto_locked && status.motion_enabled &&
            status.reason == RemoteReason::None &&
            status.age_ms < orc_profile::kRemoteLeaseStopMs;
        assist_input.boost_clearance_allowed = startup_boost_clearance_allowed(
            input, now_us, now_ms, target);
        assist_input.command_interrupted =
            input.remote.startup_assist_interrupted || remote_.lease_gap_stopped();
        assist_input.zero_command = twist_is_zero(target) &&
                                    twist_is_zero(remote_.output());
        assist_input.encoder_sample_valid = input.sample.encoder_sample_valid;
        assist_input.odometry_valid = odometry.valid;
        assist_input.odometry_outlier = odometry.outlier;
        assist_input.delta_e1_ticks = odometry.delta_e1_ticks;
        assist_input.delta_e2_ticks = odometry.delta_e2_ticks;
        assist_input.target = target;
        return assist_input;
    }

    void update_actuators(const ControlCycleInput& input, uint32_t now_us) {
        const OrcHardwareSample& sample = input.sample;
        if (diagnostic_) {
            request_stop(StopReason::kDiagnosticMode);
        } else {
            const uint64_t now_ms = input.clock_ms ? input.clock_ms() : now_us / 1000;
            if (remote_.refresh_lease_expiry(now_ms)) {
                latest_.teleop = {};
                control_.set_agent_connected(false);
            }
            encoder_start_assist_output_ = encoder_start_assist_.update(
                startup_assist_input(input, now_us, now_ms));
            if (encoder_start_assist_output_.new_arm_episode)
                startup_assist_stall_latched_ = false;
            if (encoder_start_assist_output_.startup_stall)
                startup_assist_stall_latched_ = true;

            if (encoder_start_assist_output_.stop_and_disarm) {
                const bool startup_stall = encoder_start_assist_output_.startup_stall;
                request_stop(startup_stall ? StopReason::kEncoderStartupStall
                                           : StopReason::kAgentDisconnected,
                             startup_stall ? RemoteReason::Interlock
                                           : RemoteReason::OdomFault);
            } else {
                latest_.stop_reason = control_.update(
                    now_us, encoder_start_assist_output_.duty_floor,
                    encoder_start_assist_output_.release_progress);
                if (latest_.stop_reason == StopReason::kHardwareNotMeasured ||
                    latest_.stop_reason == StopReason::kInvalidCommand) {
                    remote_.disarm(RemoteReason::Interlock);
                }
                wheel_stop_attempted_ = control_.stop_attempted();
                motor_faulted_ = latest_.stop_reason == StopReason::kMotorIoFailure;
                update_conveyor(sample);
                if (!health_.control_deadline_ok) {
                    request_stop(StopReason::kControlDeadlineMissed);
                }
            }
        }
        if (motor_faulted_) handle_motor_failure();
    }

    void update_conveyor(const OrcHardwareSample& sample) {
        ConveyorInterlocks interlocks;
        interlocks.ps4_live = health_.ps4_connected && !suppress_conveyor_ &&
                              !ps4_source_recovery_pending_;
        interlocks.motor_driver_ready = health_.motor_driver_ready;
        interlocks.motor_driver_io_ok = last_hw_.motor_driver_io_ok;
        interlocks.heartbeat_alive = health_.heartbeat_alive && health_.control_deadline_ok;
        interlocks.control_watchdog_ready = health_.control_watchdog_ready;
        interlocks.motor_io_faulted = motor_faulted_;
        if (!conveyor_control_.update(sample.gamepad.leftTriggerAnalog,
                                      sample.gamepad.rightTriggerAnalog, interlocks)) {
            motor_faulted_ = true;
        }
        conveyor_stop_attempted_ = conveyor_control_.stop_attempted();
    }

    // The only full-stop policy in this controller. Lower-level stop attempts
    // are recorded, including failures; retry is on the next control cycle.
    void request_stop(StopReason reason,
                      RemoteReason remote_reason = RemoteReason::Interlock) {
        remote_.disarm(remote_reason);
        control_.set_agent_connected(false);
        control_.reset_startup_duty_floor();
        encoder_start_assist_.abort_attempt();
        encoder_start_assist_output_.state = encoder_start_assist_.state();
        encoder_start_assist_output_.duty_floor = 0.0f;
        encoder_start_assist_output_.release_progress = 1.0f;
        encoder_start_assist_output_.startup_stall = startup_assist_stall_latched_;
        if (!wheel_stop_attempted_) {
            wheel_stop_attempted_ = true;
            if (!motors_.stop_all()) motor_faulted_ = true;
        }
        if (!conveyor_stop_attempted_) {
            conveyor_stop_attempted_ = true;
            if (!conveyor_.stop()) motor_faulted_ = true;
        }
        latest_.stop_reason = motor_faulted_ ? StopReason::kMotorIoFailure : reason;
    }

    void handle_motor_failure() {
        motor_faulted_ = true;
        request_stop(StopReason::kMotorIoFailure);
        mark_motor_fault();
    }

    void mark_motor_fault() {
        health_.motor_driver_ready = false;
        last_hw_.motor_driver_ready = false;
        last_hw_.motor_driver_io_ok = false;
        latest_.stop_reason = StopReason::kMotorIoFailure;
    }

    void refresh_snapshot(uint32_t now_us) {
        const TwistCmd& command = latest_.teleop.twist;
        const bool active = std::fabs(command.vx) > 1e-4f ||
            std::fabs(command.vy) > 1e-4f || std::fabs(command.wz) > 1e-4f;
        latest_.remote = remote_.status();
        if (latest_.remote.selected_source == ControlSource::Ps4) {
            if (!outputs_safe() || !calibration_ready_) {
                latest_.ps4_drive_gate = Ps4DriveGate::kHardwareInterlock;
            } else if (!health_.ps4_connected) {
                latest_.ps4_drive_gate = last_hw_.ps4_receiver_ready
                    ? Ps4DriveGate::kPacketNotFresh : Ps4DriveGate::kReceiverUnavailable;
            }
        }
        health_.remote_enabled = latest_.remote.motion_enabled;
        latest_.state = state_machine_.update(diagnostic_, calibration_ready_,
            health_, active && latest_.stop_reason == StopReason::kNone);
        latest_.fault = state_machine_.fault();
        latest_.captured_at_us = now_us;
        latest_.heartbeat_alive = health_.heartbeat_alive && heartbeat_.alive(now_us);
        latest_.control_deadline_ok = health_.control_deadline_ok;
        latest_.ps4_connected = health_.ps4_connected;
        latest_.motor_driver_ready = last_hw_.motor_driver_ready;
        latest_.motor_driver_io_ok = last_hw_.motor_driver_io_ok;
        latest_.ps4_receiver_ready = last_hw_.ps4_receiver_ready;
        latest_.ps4_packet_bytes = last_hw_.ps4_packet_bytes;
        latest_.ps4_status_byte = last_hw_.ps4_status_byte;
        latest_.imu_ready = last_hw_.imu_ready;
        latest_.odometry_calibration_ready = odometry_.calibration_valid();
        latest_.odometry = odometry_.telemetry();
        latest_.encoder_start_assist_state = encoder_start_assist_output_.state;
        latest_.encoder_start_assist_duty_floor = control_.last_startup_duty_floor();
        latest_.encoder_start_assist_stalled = startup_assist_stall_latched_;
        for (int i = 0; i < 4; ++i) latest_.motor_duty[i] = motors_.get_commanded_duty(i);
        latest_.conveyor_percent = conveyor_.get_commanded_percent();
    }

    IMotors& motors_;
    IConveyor& conveyor_;
    ControlLoop& control_;
    Odometry& odometry_;
    Ps4Mapper& mapper_;
    ConveyorControl conveyor_control_;
    EncoderStartAssist encoder_start_assist_;
    RemoteLease remote_;
    BatteryGuard battery_{orc_profile::kBatteryLowV, orc_profile::kBatteryCriticalV};
    // Two missed revolutions at the 5 Hz scan rate.
    static constexpr uint32_t kProximityFreshUs = 500000;
    static constexpr uint64_t kProximityFreshMs = 500;
    static constexpr float kProximityTranslationThresholdMps = 0.005f;
    static constexpr float kProximityRotationThresholdRadps = 0.02f;
    static constexpr float kProximitySameHeadingCosine = 0.999f;
    const proximity::Geometry proximity_geometry_{
        orc_robot_config::lidar_offset_x, orc_robot_config::lidar_offset_y,
        orc_robot_config::footprint_half_length, orc_robot_config::footprint_half_width,
        orc_robot_config::lidar_offset_yaw};
    bool proximity_hold_active_ = false;
    uint32_t proximity_hold_scan_seq_ = 0;
    uint8_t proximity_clear_scans_ = 0;
    TwistCmd proximity_hold_target_{};
    bool have_proximity_scan_sequence_ = false;
    uint32_t last_proximity_scan_sequence_ = 0;
    uint64_t last_proximity_scan_seen_ms_ = 0;
    bool ps4_recovery_pending_ = false;
    bool ps4_source_recovery_pending_ = false;
    uint32_t ps4_stop_packet_us_ = 0;
    bool suppress_conveyor_ = false;
    bool cross_released_ = false;
    const bool calibration_ready_;
    const bool diagnostic_;
    RuntimeHeartbeat heartbeat_{250000};
    RuntimeStateMachine state_machine_;
    RuntimeHealth health_{};
    OrcHardwareStatus last_hw_{};
    TelemetrySnapshot latest_{};
    uint32_t cycle_started_us_ = 0;
    uint32_t last_sensor_us_ = 0;
    bool have_sensor_time_ = false;
    bool wheel_stop_attempted_ = false;
    bool conveyor_stop_attempted_ = false;
    bool motor_faulted_ = false;
    bool deadline_counted_ = false;
    EncoderStartAssistOutput encoder_start_assist_output_{};
    bool startup_assist_stall_latched_ = false;
    uint32_t max_cycle_us_ = 0;
    uint32_t deadline_misses_ = 0;
};
