#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>

#include "control_loop/runtime_controller.h"
#include "drivers/motor_command_adapter.h"
#include "teleop/remote_mailbox.h"

namespace {
uint64_t g_runtime_clock_ms = 0;
uint64_t g_runtime_clock_sequence_values[4] = {};
size_t g_runtime_clock_sequence_size = 0;
size_t g_runtime_clock_sequence_index = 0;

uint64_t runtime_clock_ms() { return g_runtime_clock_ms; }
uint64_t runtime_clock_sequence_ms() {
    if (g_runtime_clock_sequence_size == 0) return g_runtime_clock_ms;
    const size_t index = std::min(g_runtime_clock_sequence_index,
                                  g_runtime_clock_sequence_size - 1);
    ++g_runtime_clock_sequence_index;
    return g_runtime_clock_sequence_values[index];
}

class RuntimeDriver {
public:
    void setMotors(uint8_t, int) {
        ++writes;
        ok = !fail_write && static_cast<int>(writes) != fail_on_write;
    }
    void stop(uint8_t) { ++stops; ok = !fail_stop; }
    bool communicationOk() const { return ok; }
    bool ok = true;
    bool fail_write = false;
    bool fail_stop = false;
    int fail_on_write = -1;
    unsigned writes = 0;
    unsigned stops = 0;
};

class RuntimeControllerTest : public ::testing::Test {
protected:
    explicit RuntimeControllerTest(bool select_ps4 = true,
                                   bool encoder_start_assist_enabled = false)
        : motors(driver), kinematics(0.085f, 0.120f, 0.03f),
          control(motors, kinematics, orc_profile::kWheelDutyReferenceMps, true),
          odometry(OdometryCalibration{0.085f, 0.120f, 0.03f, 1498.0f,
                                       1, 1, 1, 0.0f, true, 3.0f, 8.0f}),
          runtime(motors, motors, control, odometry, mapper, true, false,
                  encoder_start_assist_enabled) {
        runtime.begin(100000);
        hw.motor_driver_ready = true;
        hw.motor_driver_io_ok = true;
        hw.ps4_receiver_ready = true;
        hw.imu_ready = true;
        sample.encoder_sample_valid = true;
        sample.gyro_sample_valid = true;
        sample.battery_v = 12.0f;
        if (select_ps4) {
            sample.gamepad_live = true;
            sample.gamepad_connected = true;
            RemoteInput selected{};
            selected.set_source = true;
            selected.source = ControlSource::Ps4;
            runtime.step(ControlCycleInput{100000, 101000, sample, hw, true, false,
                                           nullptr, selected});
            runtime.finish(ControlCycleEnd{102000, 0});
            // Ignore the safe zero output sent while applying the test source.
            driver.writes = 0;
            driver.stops = 0;
        }
    }
    void tick(uint32_t now, bool ps4 = false) {
        sample.gamepad_live = ps4;
        sample.gamepad_packet_us = now;
        sample.encoder_sample_us = now;
        step_with_clear_scan(ControlCycleInput{now, now + 1000, sample, hw, true});
        runtime.finish(ControlCycleEnd{now + 2000, 0});
    }
    const proximity::Scan* fresh_scan(uint32_t at_us) {
        clear_scan_.at_us = at_us;
        if (++clear_scan_seq_ == 0) ++clear_scan_seq_;
        clear_scan_.seq = clear_scan_seq_;
        clear_scan_.observed_rays = proximity::Scan::kMaxPoints;
        return &clear_scan_;
    }
    void step_with_clear_scan(ControlCycleInput input) {
        input.proximity = fresh_scan(input.now_us);
        runtime.step(input);
    }
    void expect_stopped() {
        for (int i = 0; i < 4; ++i) EXPECT_FLOAT_EQ(motors.get_commanded_duty(i), 0.0f);
        EXPECT_EQ(motors.get_commanded_percent(), 0);
    }
    RuntimeDriver driver;
    MotorCommandAdapter<RuntimeDriver> motors;
    MecanumKinematics kinematics;
    ControlLoop control;
    Odometry odometry;
    Ps4Mapper mapper;
    RuntimeController runtime;
    OrcHardwareStatus hw{};
    OrcHardwareSample sample{};
    proximity::Scan clear_scan_{};
    uint32_t clear_scan_seq_ = 0;
};










TEST_F(RuntimeControllerTest, MissingWatchdogRegistrationBlocksAllActuation) {
    sample.gamepad_live = true;
    sample.gamepad_packet_us = 100000;
    sample.gamepad.leftY = 100;
    sample.gamepad.rightTriggerAnalog = 1023;
    step_with_clear_scan(ControlCycleInput{100000, 101000, sample, hw, false});
    expect_stopped();
    EXPECT_EQ(driver.writes, 0u);
    EXPECT_EQ(runtime.snapshot().fault, RuntimeFault::kControlWatchdogUnavailable);
}

TEST_F(RuntimeControllerTest, Ps4PacketAgeUsesCurrentTimeAfterPolling) {
    sample.gamepad_live = true;
    sample.gamepad.leftY = 100;
    sample.gamepad.rightTriggerAnalog = 1023;
    sample.gamepad_packet_us = 0;
    runtime.begin(126000);
    step_with_clear_scan(ControlCycleInput{126000, 127000, sample, hw, true});
    expect_stopped();
    EXPECT_FALSE(runtime.snapshot().ps4_connected);
}

TEST_F(RuntimeControllerTest, LostCommandSourceStopsDriveAndConveyorTogether) {
    sample.gamepad.leftY = 100;
    sample.gamepad.rightTriggerAnalog = 1023;
    tick(100000, true);
    EXPECT_GT(motors.get_commanded_duty(0), 0.0f);
    EXPECT_EQ(motors.get_commanded_percent(), 100);
    tick(120000, false);
    expect_stopped();
    EXPECT_EQ(runtime.snapshot().fault, RuntimeFault::kCommandSourceUnavailable);
}

TEST_F(RuntimeControllerTest, PollOverrunPreventsAnyNonzeroWriteAndRecoversNextCycle) {
    sample.gamepad_live = true;
    sample.gamepad.leftY = 100;
    sample.gamepad_packet_us = 100000;
    step_with_clear_scan(ControlCycleInput{100000, 120000, sample, hw, true});
    runtime.finish(ControlCycleEnd{121000, 1});
    expect_stopped();
    EXPECT_EQ(driver.writes, 0u);
    EXPECT_EQ(runtime.snapshot().fault, RuntimeFault::kControlDeadlineMissed);
    EXPECT_EQ(runtime.snapshot().control_deadline_misses, 1u);
    EXPECT_FALSE(runtime.snapshot().control_deadline_ok);
    tick(140000, true);
    EXPECT_EQ(runtime.snapshot().state, RuntimeState::kDriving);
    EXPECT_EQ(runtime.snapshot().control_deadline_misses, 1u);
    EXPECT_TRUE(runtime.snapshot().control_deadline_ok);
}

TEST_F(RuntimeControllerTest, DeadlineHealthRecoversEvenWhenCalibrationFaultMasksState) {
    ControlLoop locked_control(motors, kinematics, 0.35f, false);
    RuntimeController locked(motors, motors, locked_control, odometry, mapper,
                             false, false);
    locked.begin(100000);
    sample.gamepad_live = true;
    sample.gamepad_packet_us = 100000;
    locked.step(ControlCycleInput{100000, 120000, sample, hw, true, false, nullptr, {},
                                  nullptr, fresh_scan(120000)});
    locked.finish(ControlCycleEnd{121000, 1});
    EXPECT_EQ(locked.snapshot().fault, RuntimeFault::kCalibration);
    EXPECT_FALSE(locked.snapshot().control_deadline_ok);
    EXPECT_EQ(locked.snapshot().control_deadline_misses, 1u);

    sample.gamepad_packet_us = 140000;
    sample.encoder_sample_us = 140000;
    locked.step(ControlCycleInput{140000, 141000, sample, hw, true, false, nullptr, {},
                                  nullptr, fresh_scan(141000)});
    locked.finish(ControlCycleEnd{142000, 0});
    EXPECT_EQ(locked.snapshot().fault, RuntimeFault::kCalibration);
    EXPECT_TRUE(locked.snapshot().control_deadline_ok);
    EXPECT_EQ(locked.snapshot().control_deadline_misses, 1u);
}

uint32_t late_clock() { return 120000; }

TEST_F(RuntimeControllerTest, ClockIsRecheckedBeforeWritingMotors) {
    sample.gamepad_live = true;
    sample.gamepad_packet_us = 100000;
    sample.gamepad.leftY = 100;
    step_with_clear_scan(ControlCycleInput{100000, 101000, sample, hw, true, false,
                                           late_clock});
    expect_stopped();
    EXPECT_EQ(driver.writes, 0u);
}

TEST_F(RuntimeControllerTest, WriteOverrunStopsOutputsBeforeNextSleep) {
    sample.gamepad.leftY = 100;
    sample.gamepad.rightTriggerAnalog = 1023;
    tick(100000, true);
    runtime.finish(ControlCycleEnd{125000, 1});
    expect_stopped();
    EXPECT_EQ(runtime.snapshot().stop_reason, StopReason::kControlDeadlineMissed);
    EXPECT_EQ(runtime.snapshot().control_max_cycle_us, 25000u);
}

uint32_t after_stop_clock() { return 130000; }

TEST_F(RuntimeControllerTest, TimingIncludesStopTransactionsAfterOverrun) {
    sample.gamepad.leftY = 100;
    tick(100000, true);
    runtime.finish(ControlCycleEnd{125000, 1, false, after_stop_clock});
    expect_stopped();
    EXPECT_EQ(runtime.snapshot().control_cycle_us, 30000u);
    EXPECT_EQ(runtime.snapshot().captured_at_us, 130000u);
}

TEST_F(RuntimeControllerTest, TaskStallStopsDriveEvenWithLivePs4) {
    sample.gamepad.leftY = 100;
    tick(100000, true);
    EXPECT_GT(motors.get_commanded_duty(0), 0.0f);
    tick(360000, true);
    expect_stopped();
    EXPECT_FALSE(runtime.snapshot().heartbeat_alive);
}

TEST_F(RuntimeControllerTest, MotorWriteFailureStopsBeltAndRequiresReconnect) {
    sample.gamepad.leftY = 100;
    sample.gamepad.rightTriggerAnalog = 1023;
    driver.fail_write = true;
    tick(100000, true);
    expect_stopped();
    EXPECT_TRUE(motors.io_faulted());
    EXPECT_EQ(runtime.snapshot().fault, RuntimeFault::kMotorDriver);
    EXPECT_EQ(runtime.snapshot().stop_reason, StopReason::kMotorIoFailure);
    driver.fail_write = false;
    tick(120000, true);
    expect_stopped();
    // Hardware reconnect clears this latch only after begin + stop succeeds.
    motors.clear_io_fault();
    tick(140000, true);
    EXPECT_EQ(runtime.snapshot().state, RuntimeState::kDriving);
}

TEST_F(RuntimeControllerTest, MotorFailureStopsEachActuatorOnceAcrossAllCycleStages) {
    driver.fail_write = true;
    sample.gamepad_live = true;
    sample.gamepad_packet_us = 100000;
    sample.gamepad.leftY = 100;
    sample.gamepad.rightTriggerAnalog = 1023;
    step_with_clear_scan(ControlCycleInput{100000, 101000, sample, hw, true});
    EXPECT_EQ(driver.stops, 2u);
    runtime.finish(ControlCycleEnd{125000, 1, true});
    runtime.watchdog_failure(126000);
    expect_stopped();
    EXPECT_EQ(driver.stops, 2u);
    EXPECT_EQ(runtime.snapshot().stop_reason, StopReason::kMotorIoFailure);
    EXPECT_EQ(runtime.snapshot().fault, RuntimeFault::kMotorDriver);
}

TEST_F(RuntimeControllerTest, FailedStopRetriesOnlyOnNextControlCycle) {
    sample.gamepad.leftY = 100;
    tick(100000, true);
    driver.fail_stop = true;
    const unsigned previous_stops = driver.stops;
    tick(120000, false);
    EXPECT_EQ(driver.stops, previous_stops + 2u);
    runtime.finish(ControlCycleEnd{145000, 1, true});
    EXPECT_EQ(driver.stops, previous_stops + 2u);
    tick(160000, false);
    EXPECT_EQ(driver.stops, previous_stops + 4u);
    EXPECT_EQ(runtime.snapshot().fault, RuntimeFault::kMotorDriver);
}

TEST_F(RuntimeControllerTest, ConveyorWriteFailureAlsoStopsWheelsWithoutDuplicateStops) {
    driver.fail_on_write = 5;  // Four wheel writes succeed, then the belt fails.
    sample.gamepad.leftY = 100;
    sample.gamepad.rightTriggerAnalog = 1023;
    tick(100000, true);
    expect_stopped();
    EXPECT_EQ(driver.writes, 5u);
    EXPECT_EQ(driver.stops, 2u);
    EXPECT_EQ(runtime.snapshot().stop_reason, StopReason::kMotorIoFailure);
    EXPECT_EQ(runtime.snapshot().fault, RuntimeFault::kMotorDriver);
}

TEST_F(RuntimeControllerTest, ExternalFaultReconciliationDoesNotRepeatCompletedStops) {
    hw.motor_driver_ready = false;
    hw.motor_driver_io_ok = false;
    step_with_clear_scan(ControlCycleInput{100000, 101000, sample, hw, true});
    EXPECT_EQ(driver.stops, 2u);
    runtime.finish(ControlCycleEnd{102000, 0, true});
    EXPECT_EQ(driver.stops, 2u);
    EXPECT_FALSE(runtime.snapshot().motor_driver_ready);
    EXPECT_EQ(runtime.snapshot().stop_reason, StopReason::kMotorIoFailure);
}

TEST_F(RuntimeControllerTest, BatteryReadFailureCannotLeaveDrivingStatus) {
    sample.gamepad.leftY = 100;
    tick(100000, true);
    hw.motor_driver_io_ok = false;
    sample.battery_v = 0.0f;
    tick(120000, true);
    expect_stopped();
    EXPECT_EQ(runtime.snapshot().fault, RuntimeFault::kMotorDriver);
    EXPECT_FALSE(runtime.snapshot().motor_driver_io_ok);
}

TEST_F(RuntimeControllerTest, WatchdogFeedFailureStopsBothOutputs) {
    sample.gamepad.leftY = 100;
    sample.gamepad.rightTriggerAnalog = 1023;
    tick(100000, true);
    runtime.watchdog_failure(103000);
    expect_stopped();
    EXPECT_EQ(runtime.snapshot().fault, RuntimeFault::kControlWatchdogUnavailable);
    EXPECT_FALSE(runtime.snapshot().control_watchdog_ready);
}

TEST_F(RuntimeControllerTest, SnapshotReadIsPureAndAgeIsWrapSafe) {
    sample.gamepad.leftY = 100;
    tick(100000, true);
    const unsigned writes = driver.writes;
    TelemetrySnapshot original = runtime.snapshot();
    original.captured_at_us = 0xFFFF0000u;
    const auto fresh = telemetry_snapshot_for_read(original, original.captured_at_us + 249999u);
    EXPECT_FALSE(fresh.stale);
    const auto stale = telemetry_snapshot_for_read(original, original.captured_at_us + 250000u);
    EXPECT_TRUE(stale.stale);
    EXPECT_FALSE(stale.heartbeat_alive);
    EXPECT_FALSE(stale.control_deadline_ok);
    EXPECT_EQ(stale.fault, RuntimeFault::kHeartbeatExpired);
    EXPECT_GT(stale.motor_duty[0], 0.0f);  // Actual stop cannot be inferred.
    EXPECT_TRUE(original.heartbeat_alive);
    EXPECT_EQ(driver.writes, writes);
}

TEST_F(RuntimeControllerTest, CalibrationLockLeavesConveyorIndependent) {
    ControlLoop locked_control(motors, kinematics, 0.35f, false);
    RuntimeController locked(motors, motors, locked_control, odometry, mapper,
                             false, false);
    locked.begin(100000);
    sample.gamepad_live = true;
    sample.gamepad_packet_us = 100000;
    sample.gamepad.leftY = 100;
    sample.gamepad.rightTriggerAnalog = 1023;
    locked.step(ControlCycleInput{100000, 101000, sample, hw, true, false, nullptr, {},
                                  nullptr, fresh_scan(101000)});
    EXPECT_FLOAT_EQ(motors.get_commanded_duty(0), 0.0f);
    EXPECT_EQ(motors.get_commanded_percent(), 100);
    EXPECT_EQ(locked.snapshot().state, RuntimeState::kCalibrationLocked);
}

TEST_F(RuntimeControllerTest, DiagnosticImageNeverAppliesActuation) {
    RuntimeController diagnostic(motors, motors, control, odometry, mapper,
                                 true, true);
    diagnostic.begin(100000);
    sample.gamepad_live = true;
    sample.gamepad_packet_us = 100000;
    sample.gamepad.leftY = 100;
    sample.gamepad.rightTriggerAnalog = 1023;
    diagnostic.step(ControlCycleInput{100000, 101000, sample, hw, true});
    expect_stopped();
    EXPECT_EQ(driver.writes, 0u);
    EXPECT_EQ(diagnostic.snapshot().state, RuntimeState::kDiagnostic);
}

TEST_F(RuntimeControllerTest, OdometryDiscardsTickGapAfterMissingEncoderSample) {
    tick(100000);
    sample.encoder_sample_valid = false;
    tick(120000);
    sample.encoder_sample_valid = true;
    sample.raw_e1_ticks = 4;
    sample.raw_e2_ticks = 4;
    tick(140000);
    EXPECT_FALSE(runtime.snapshot().odometry.valid);
    EXPECT_EQ(runtime.snapshot().odometry.status, OdometryStatus::kBaselinePending);
    sample.raw_e1_ticks = 6;
    sample.raw_e2_ticks = 6;
    tick(160000);
    EXPECT_TRUE(runtime.snapshot().odometry.valid);
    EXPECT_NEAR(runtime.snapshot().odometry.body_velocity.vx,
                2.0f * 2.0f * 3.14159265f * 0.03f / 1498.0f / 0.02f, 1e-6f);
}
class RuntimeRemoteTest : public RuntimeControllerTest {
protected:
    explicit RuntimeRemoteTest(bool encoder_start_assist_enabled = false)
    : RuntimeControllerTest(false, encoder_start_assist_enabled)
    {
    }

    RemoteMailbox<std::mutex> box;
    const proximity::Scan* scan = nullptr;
    proximity::Scan clear_scan{};
    bool scan_absent = false;
    void select_ps4(uint32_t ms = 80) {
        sample.gamepad_live = true;
        sample.gamepad_connected = true;
        sample.gamepad = {};
        box.set_source(ControlSource::Ps4);
        cycle(ms);
        ASSERT_EQ(runtime.snapshot().remote.selected_source, ControlSource::Ps4);
    }
    void cycle(uint32_t ms, bool watchdog = true, bool late = false) {
        const uint32_t us = ms * 1000;
        g_runtime_clock_ms = ms;
        sample.gamepad_packet_us = us;
        sample.encoder_sample_us = us;
        if (scan == nullptr && !scan_absent) {
            uint32_t next_seq = clear_scan.seq + 1;
            if (next_seq == 0) next_seq = 1;
            clear_scan = {};
            clear_scan.at_us = us;
            clear_scan.seq = next_seq;
            clear_scan.observed_rays = proximity::Scan::kMaxPoints;
        }
        const proximity::Scan* current_scan = scan_absent ? nullptr :
            (scan != nullptr ? scan : &clear_scan);
        runtime.step({us, us, sample, hw, watchdog, late, nullptr, box.take(),
                      runtime_clock_ms, current_scan});
        runtime.finish({us + 1000});
    }
    void cycle_at_us(uint32_t now_us, uint64_t now_ms) {
        g_runtime_clock_ms = now_ms;
        sample.gamepad_packet_us = now_us;
        sample.encoder_sample_us = now_us;
        const proximity::Scan* current_scan = scan_absent ? nullptr :
            (scan != nullptr ? scan : &clear_scan);
        runtime.step({now_us, now_us, sample, hw, true, false, nullptr, box.take(),
                      runtime_clock_ms, current_scan});
        runtime.finish({now_us + 1000});
    }
    void cycle_with_lease_age_straddling(uint32_t sample_ms,
                                         uint64_t selection_ms,
                                         uint64_t actuation_ms) {
        g_runtime_clock_sequence_values[0] = selection_ms;
        g_runtime_clock_sequence_values[1] = actuation_ms;
        g_runtime_clock_sequence_size = 2;
        g_runtime_clock_sequence_index = 0;
        const uint32_t now_us = sample_ms * 1000;
        sample.gamepad_packet_us = now_us;
        sample.encoder_sample_us = now_us;
        clear_scan = {};
        clear_scan.at_us = now_us;
        clear_scan.seq = 9001;
        clear_scan.observed_rays = proximity::Scan::kMaxPoints;
        scan = nullptr;
        scan_absent = false;
        runtime.step({now_us, now_us, sample, hw, true, false, nullptr, box.take(),
                      runtime_clock_sequence_ms, &clear_scan});
        runtime.finish({now_us + 1000});
        g_runtime_clock_sequence_size = 0;
        g_runtime_clock_sequence_index = 0;
    }
    void drive(bool auto_mode = false) {
        box.replace_session(41);
        cycle(100);
        box.command({2, 120, {}});
        box.arm(120);
        cycle(120);
        ASSERT_TRUE(runtime.snapshot().remote.armed);
        box.command({4, 140, {.1f, 0, 0}, auto_mode});
        cycle(140);
        ASSERT_GT(motors.get_commanded_duty(0), 0);
        ASSERT_EQ(runtime.snapshot().state, RuntimeState::kDriving);
    }
    void arm_and_wait_for_baseline() {
        box.replace_session(41);
        cycle(100);
        box.command({2, 120, {}});
        box.arm(120);
        cycle(120);
        ASSERT_TRUE(runtime.snapshot().remote.armed);
        uint32_t sequence = 4;
        for (uint32_t ms = 140; ms <= 240; ms += 20, sequence += 2) {
            box.command({sequence, ms, {}, true});
            cycle(ms);
        }
    }
    void command_auto(uint32_t ms, uint32_t sequence, const TwistCmd& target,
                      bool auto_mode = true) {
        box.command({sequence, ms, target, auto_mode});
        cycle(ms);
    }
    void interlocked() {
        expect_stopped();
        EXPECT_FALSE(runtime.snapshot().remote.armed);
        EXPECT_FALSE(runtime.snapshot().remote.motion_enabled);
        EXPECT_FALSE(runtime.snapshot().remote.auto_locked);
        EXPECT_EQ(runtime.snapshot().remote.reason, RemoteReason::Interlock);
    }
    void odom_faulted() {
        expect_stopped();
        EXPECT_FALSE(runtime.snapshot().remote.armed);
        EXPECT_FALSE(runtime.snapshot().remote.motion_enabled);
        EXPECT_FALSE(runtime.snapshot().remote.auto_locked);
        EXPECT_EQ(runtime.snapshot().remote.reason, RemoteReason::OdomFault);
        EXPECT_EQ(static_cast<uint8_t>(runtime.snapshot().remote.reason), 11);
        EXPECT_FLOAT_EQ(runtime.snapshot().teleop.twist.vx, 0);
        EXPECT_FLOAT_EQ(runtime.snapshot().teleop.twist.vy, 0);
        EXPECT_FLOAT_EQ(runtime.snapshot().teleop.twist.wz, 0);
    }
};

proximity::Scan obstacle_ahead(float gap_m, uint32_t at_us);

class RuntimeStartAssistTest : public RuntimeRemoteTest {
protected:
    RuntimeStartAssistTest() : RuntimeRemoteTest(true) {}
};

TEST_F(RuntimeRemoteTest, EncoderStartAssistFeatureOffKeepsNominalRemoteDuty) {
    arm_and_wait_for_baseline();
    command_auto(260, 20, {0.10f, 0.0f, 0.0f});

    EXPECT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kDisabled);
    EXPECT_LT(std::fabs(motors.get_commanded_duty(0)), 0.70f);
}

TEST_F(RuntimeStartAssistTest, OnlyGuardedRvizAutoForwardUsesTheStartupFloor) {
    arm_and_wait_for_baseline();
    command_auto(260, 20, {0.10f, 0.0f, 0.0f});

    EXPECT_TRUE(runtime.snapshot().remote.auto_locked);
    EXPECT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kBoosting);
    EXPECT_NEAR(runtime.snapshot().encoder_start_assist_duty_floor, 0.70f, 1e-6f);
    for (int wheel = 0; wheel < 4; ++wheel)
        EXPECT_NEAR(motors.get_commanded_duty(wheel), 0.70f, 1e-6f);
}

TEST_F(RuntimeStartAssistTest, SubthresholdVelocityRampPreservesTheStationaryBaseline) {
    arm_and_wait_for_baseline();
    uint32_t sequence = 20;
    uint32_t ms = 260;
    for (float vx : {0.025f, 0.050f, 0.075f}) {
        command_auto(ms, sequence, {vx, 0.0f, 0.0f});
        EXPECT_EQ(runtime.snapshot().encoder_start_assist_state,
                  EncoderStartAssistState::kReady);
        EXPECT_LT(runtime.snapshot().encoder_start_assist_duty_floor, 0.70f);
        ms += 20;
        sequence += 2;
    }

    command_auto(ms, sequence, {0.10f, 0.0f, 0.0f});
    EXPECT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kBoosting);
    EXPECT_NEAR(runtime.snapshot().encoder_start_assist_duty_floor, 0.70f, 1e-6f);
}

TEST_F(RuntimeStartAssistTest, RvizManualAndUnsupportedReverseStayOnNormalControl) {
    arm_and_wait_for_baseline();
    command_auto(260, 20, {0.10f, 0.0f, 0.0f}, false);
    EXPECT_FALSE(runtime.snapshot().remote.auto_locked);
    EXPECT_NE(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kBoosting);
    EXPECT_LT(std::fabs(motors.get_commanded_duty(0)), 0.70f);

    sample.gamepad.leftY = 0;
    box.command({22, 280, {-0.10f, 0.0f, 0.0f}, true});
    cycle(280);
    EXPECT_NE(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kBoosting);
    EXPECT_LT(motors.get_commanded_duty(0), 0.0f);
}

TEST_F(RuntimeStartAssistTest, Ps4ManualCannotUseStartupAssist) {
    select_ps4();
    sample.gamepad.leftY = 100;
    cycle(100);

    EXPECT_NE(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kBoosting);
    EXPECT_FLOAT_EQ(motors.get_commanded_duty(0), 1.0f);
}

TEST_F(RuntimeStartAssistTest, MissingScanCancelsAnOtherwiseEligibleAutoStart) {
    arm_and_wait_for_baseline();
    scan_absent = true;
    command_auto(260, 20, {0.10f, 0.0f, 0.0f});

    EXPECT_FALSE(runtime.snapshot().remote.motion_enabled);
    EXPECT_EQ(runtime.snapshot().remote.reason, RemoteReason::ProximityStop);
    EXPECT_NE(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kBoosting);
    expect_stopped();
}

TEST_F(RuntimeStartAssistTest, ObstacleGuardRunsBeforeTheStartupFloor) {
    arm_and_wait_for_baseline();
    proximity::Scan blocked = obstacle_ahead(0.20f, 260000);
    scan = &blocked;
    command_auto(260, 20, {0.10f, 0.0f, 0.0f});

    EXPECT_EQ(runtime.snapshot().remote.reason, RemoteReason::ProximityStop);
    EXPECT_NE(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kBoosting);
    expect_stopped();
}

TEST_F(RuntimeStartAssistTest, BoostWaitsForFullTrialSpeedStoppingClearance) {
    arm_and_wait_for_baseline();
    proximity::Scan nearby = obstacle_ahead(0.45f, 260000);
    scan = &nearby;
    command_auto(260, 20, {0.10f, 0.0f, 0.0f});

    EXPECT_TRUE(runtime.snapshot().remote.motion_enabled);
    EXPECT_EQ(runtime.snapshot().remote.reason, RemoteReason::None);
    EXPECT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kReady);
    EXPECT_LT(std::fabs(motors.get_commanded_duty(0)), 0.70f);
}

TEST_F(RuntimeStartAssistTest, NewObstacleInsideBoostClearanceCancelsBoostToNominalControl) {
    arm_and_wait_for_baseline();
    command_auto(260, 20, {0.10f, 0.0f, 0.0f});
    ASSERT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kBoosting);

    proximity::Scan nearby = obstacle_ahead(0.45f, 280000);
    scan = &nearby;
    command_auto(280, 22, {0.10f, 0.0f, 0.0f});
    EXPECT_TRUE(runtime.snapshot().remote.motion_enabled);
    EXPECT_EQ(runtime.snapshot().remote.reason, RemoteReason::None);
    EXPECT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kAborted);
    EXPECT_LT(std::fabs(motors.get_commanded_duty(0)), 0.70f);
}

TEST_F(RuntimeStartAssistTest, CoalescedZeroCommandInterruptsAnActiveAttempt) {
    arm_and_wait_for_baseline();
    command_auto(260, 20, {0.10f, 0.0f, 0.0f});
    ASSERT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kBoosting);

    box.command({22, 267, {}, true});
    box.command({24, 270, {0.10f, 0.0f, 0.0f}, true});
    cycle(280);
    EXPECT_TRUE(runtime.snapshot().remote.motion_enabled);
    EXPECT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kAborted);
    EXPECT_LT(std::fabs(motors.get_commanded_duty(0)), 0.70f);
}

TEST_F(RuntimeStartAssistTest, CoalescedManualModeCommandInterruptsAnActiveAttempt) {
    arm_and_wait_for_baseline();
    command_auto(260, 20, {0.10f, 0.0f, 0.0f});
    ASSERT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kBoosting);

    box.command({22, 267, {0.10f, 0.0f, 0.0f}, false});
    box.command({24, 270, {0.10f, 0.0f, 0.0f}, true});
    cycle(280);
    EXPECT_TRUE(runtime.snapshot().remote.auto_locked);
    EXPECT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kAborted);
    EXPECT_LT(std::fabs(motors.get_commanded_duty(0)), 0.70f);
}

TEST_F(RuntimeStartAssistTest, CoalescedOutOfEnvelopeCommandInterruptsAnActiveAttempt) {
    arm_and_wait_for_baseline();
    command_auto(260, 20, {0.10f, 0.0f, 0.0f});
    ASSERT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kBoosting);

    box.command({22, 267, {-0.10f, 0.0f, 0.0f}, true});
    box.command({24, 270, {0.10f, 0.0f, 0.0f}, true});
    cycle(280);
    EXPECT_TRUE(runtime.snapshot().remote.auto_locked);
    EXPECT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kAborted);
    EXPECT_LT(std::fabs(motors.get_commanded_duty(0)), 0.70f);
}

TEST_F(RuntimeStartAssistTest, InvalidEncoderFeedbackDisarmsAndStopsBoosting) {
    arm_and_wait_for_baseline();
    command_auto(260, 20, {0.10f, 0.0f, 0.0f});
    ASSERT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kBoosting);

    sample.gyro_sample_valid = false;
    box.command({22, 280, {0.10f, 0.0f, 0.0f}, true});
    cycle(280);
    EXPECT_EQ(runtime.snapshot().remote.reason, RemoteReason::OdomFault);
    EXPECT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kAborted);
    expect_stopped();
}

TEST_F(RuntimeStartAssistTest, StopCancelsBoostAndStopsTheWheelsInTheSameCycle) {
    arm_and_wait_for_baseline();
    command_auto(260, 20, {0.10f, 0.0f, 0.0f});
    ASSERT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kBoosting);

    box.stop();
    cycle(280);
    EXPECT_EQ(runtime.snapshot().remote.reason, RemoteReason::OperatorStop);
    EXPECT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kAborted);
    expect_stopped();
}

TEST_F(RuntimeStartAssistTest, StopCancelsTheEncoderHandbackRampInTheSameCycle) {
    arm_and_wait_for_baseline();
    command_auto(260, 20, {0.10f, 0.0f, 0.0f});
    sample.raw_e1_ticks = 1;
    sample.raw_e2_ticks = 1;
    command_auto(280, 22, {0.10f, 0.0f, 0.0f});
    sample.raw_e1_ticks = 2;
    sample.raw_e2_ticks = 2;
    command_auto(300, 24, {0.10f, 0.0f, 0.0f});
    ASSERT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kHandback);

    box.stop();
    cycle(320);
    EXPECT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kAborted);
    expect_stopped();
}

TEST_F(RuntimeStartAssistTest, LeaseExpiryCancelsTheAssistAndStopsMotion) {
    arm_and_wait_for_baseline();
    command_auto(260, 20, {0.10f, 0.0f, 0.0f});
    ASSERT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kBoosting);

    cycle(460);
    EXPECT_EQ(runtime.snapshot().remote.reason, RemoteReason::LeaseStop);
    EXPECT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kAborted);
    expect_stopped();
}

TEST_F(RuntimeStartAssistTest, RenewalCannotContinueAssistAcrossAnExpiredLeaseGap) {
    arm_and_wait_for_baseline();
    command_auto(260, 20, {0.10f, 0.0f, 0.0f});
    for (uint32_t ms = 280; ms <= 440; ms += 20) cycle(ms);
    ASSERT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kBoosting);

    command_auto(461, 22, {0.10f, 0.0f, 0.0f});
    EXPECT_TRUE(runtime.snapshot().remote.motion_enabled);
    EXPECT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kAborted);
    EXPECT_LT(std::fabs(motors.get_commanded_duty(0)), 0.70f);
}

TEST_F(RuntimeStartAssistTest, LeaseExpiringBetweenSelectionAndActuationStopsTheWheels) {
    arm_and_wait_for_baseline();
    command_auto(260, 20, {0.10f, 0.0f, 0.0f});
    ASSERT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kBoosting);

    cycle_with_lease_age_straddling(459, 459, 461);
    EXPECT_EQ(runtime.snapshot().remote.reason, RemoteReason::LeaseStop);
    EXPECT_EQ(runtime.snapshot().remote.age_ms, 201);
    EXPECT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kAborted);
    expect_stopped();
}

TEST_F(RuntimeStartAssistTest, BatteryGuardCancelsBoostBeforeAnyFurtherDutyIncrease) {
    arm_and_wait_for_baseline();
    command_auto(260, 20, {0.10f, 0.0f, 0.0f});
    ASSERT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kBoosting);

    sample.battery_v = 6.5f;
    uint32_t sequence = 22;
    for (uint32_t ms = 360; ms <= 2360; ms += 100, sequence += 2) {
        command_auto(ms, sequence, {0.10f, 0.0f, 0.0f});
    }
    EXPECT_EQ(runtime.snapshot().remote.reason, RemoteReason::BatteryLow);
    EXPECT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kAborted);
    expect_stopped();
}

TEST_F(RuntimeStartAssistTest, DriverWriteFailureTakesPrecedenceOverAssistDiagnostics) {
    arm_and_wait_for_baseline();
    driver.fail_write = true;
    command_auto(260, 20, {0.10f, 0.0f, 0.0f});

    EXPECT_EQ(runtime.snapshot().stop_reason, StopReason::kMotorIoFailure);
    EXPECT_EQ(runtime.snapshot().fault, RuntimeFault::kMotorDriver);
    EXPECT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kAborted);
    expect_stopped();
}

TEST_F(RuntimeStartAssistTest, StartupStallRemainsVisibleUntilANewAuthorizedArm) {
    arm_and_wait_for_baseline();
    command_auto(260, 20, {0.10f, 0.0f, 0.0f});
    ASSERT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kBoosting);

    uint32_t sequence = 22;
    for (uint32_t ms = 360; ms <= 8260; ms += 100, sequence += 2)
        command_auto(ms, sequence, {0.10f, 0.0f, 0.0f});
    EXPECT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kStalled);
    EXPECT_EQ(runtime.snapshot().stop_reason, StopReason::kEncoderStartupStall);
    EXPECT_TRUE(runtime.snapshot().encoder_start_assist_stalled);
    expect_stopped();

    command_auto(8360, sequence, {0.10f, 0.0f, 0.0f});
    EXPECT_FALSE(runtime.snapshot().remote.armed);
    EXPECT_NE(runtime.snapshot().stop_reason, StopReason::kEncoderStartupStall);
    EXPECT_TRUE(runtime.snapshot().encoder_start_assist_stalled);

    box.command({sequence + 2, 8380, {}});
    box.arm(8380);
    cycle(8380);
    ASSERT_TRUE(runtime.snapshot().remote.armed);
    EXPECT_FALSE(runtime.snapshot().encoder_start_assist_stalled);
    EXPECT_NE(runtime.snapshot().stop_reason, StopReason::kEncoderStartupStall);

    uint32_t zero_sequence = sequence + 4;
    for (uint32_t ms = 8400; ms <= 8480; ms += 20, zero_sequence += 2) {
        box.command({zero_sequence, ms, {}, true});
        cycle(ms);
    }
    command_auto(8500, zero_sequence, {0.10f, 0.0f, 0.0f});
    EXPECT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kBoosting);
}

TEST_F(RuntimeStartAssistTest, HistoricalStallDoesNotMaskManualOrDeadlineStatus) {
    arm_and_wait_for_baseline();
    command_auto(260, 20, {0.10f, 0.0f, 0.0f});
    uint32_t sequence = 22;
    for (uint32_t ms = 360; ms <= 8260; ms += 100, sequence += 2)
        command_auto(ms, sequence, {0.10f, 0.0f, 0.0f});
    ASSERT_EQ(runtime.snapshot().stop_reason, StopReason::kEncoderStartupStall);
    ASSERT_TRUE(runtime.snapshot().encoder_start_assist_stalled);

    select_ps4(8280);
    sample.gamepad.leftY = 100;
    cycle(8300);
    EXPECT_EQ(runtime.snapshot().state, RuntimeState::kDriving);
    EXPECT_EQ(runtime.snapshot().stop_reason, StopReason::kNone);
    EXPECT_TRUE(runtime.snapshot().encoder_start_assist_stalled);
    EXPECT_GT(motors.get_commanded_duty(0), 0.0f);

    cycle(8320, true, true);
    EXPECT_EQ(runtime.snapshot().stop_reason, StopReason::kControlDeadlineMissed);
    EXPECT_TRUE(runtime.snapshot().encoder_start_assist_stalled);
    expect_stopped();
}

TEST_F(RuntimeStartAssistTest, OldAutoGoalCannotRetryUntilNewArmAndStoppedBaseline) {
    arm_and_wait_for_baseline();
    command_auto(260, 20, {0.10f, 0.0f, 0.0f});
    box.stop();
    cycle(280);

    command_auto(300, 22, {0.10f, 0.0f, 0.0f});
    EXPECT_FALSE(runtime.snapshot().remote.armed);
    EXPECT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kAborted);
    expect_stopped();

    box.command({24, 320, {}});
    box.arm(320);
    cycle(320);
    ASSERT_TRUE(runtime.snapshot().remote.armed);
    uint32_t sequence = 26;
    for (uint32_t ms = 340; ms <= 440; ms += 20, sequence += 2) {
        box.command({sequence, ms, {}, true});
        cycle(ms);
    }
    command_auto(460, 48, {0.10f, 0.0f, 0.0f});
    EXPECT_EQ(runtime.snapshot().encoder_start_assist_state,
              EncoderStartAssistState::kBoosting);
}

enum class SensorFault { ImuNotReady, GyroInvalid, EncoderInvalid, EncoderOutlier, BaselinePending };

class RuntimeOdomFaultTest : public RuntimeRemoteTest,
                             public ::testing::WithParamInterface<SensorFault> {
protected:
    void inject_fault() {
        switch (GetParam()) {
            case SensorFault::ImuNotReady: hw.imu_ready = false; break;
            case SensorFault::GyroInvalid: sample.gyro_sample_valid = false; break;
            case SensorFault::EncoderInvalid: sample.encoder_sample_valid = false; break;
            case SensorFault::EncoderOutlier: sample.raw_e1_ticks = 1000000; break;
            case SensorFault::BaselinePending: odometry.clear_tick_baseline(); break;
        }
    }
};

INSTANTIATE_TEST_SUITE_P(Sensors, RuntimeOdomFaultTest, ::testing::Values(
    SensorFault::ImuNotReady, SensorFault::GyroInvalid, SensorFault::EncoderInvalid,
    SensorFault::EncoderOutlier, SensorFault::BaselinePending));

TEST_P(RuntimeOdomFaultTest, RejectsInvalidSensorsOnAutoEntryWithArmAndCommand) {
    box.replace_session(41);
    cycle(100);
    box.command({2, 120, {}, true});
    box.arm(120);
    box.command({4, 120, {.1f, 0, 0}, true});
    sample.gamepad_live = true;  // An idle pad must not bypass the fault stop.
    inject_fault();
    const auto writes = driver.writes;
    cycle(120);
    odom_faulted();
    EXPECT_EQ(driver.writes, writes);
}

TEST_P(RuntimeOdomFaultTest, StopsRunningAutoBeforePs4CanReplaceItInTheFaultCycle) {
    drive(true);
    ASSERT_TRUE(runtime.snapshot().odometry.valid);
    inject_fault();
    sample.gamepad_live = true;
    sample.gamepad.leftY = -100;
    sample.gamepad.rightTriggerAnalog = 1023;
    const auto writes = driver.writes;
    cycle(160);
    odom_faulted();
    EXPECT_EQ(driver.writes, writes);
    cycle(180);
    EXPECT_EQ(runtime.snapshot().remote.selected_source, ControlSource::Rviz);
    expect_stopped();
}

TEST_P(RuntimeOdomFaultTest, ManualKeepsDrivingAndAllowsPs4TakeoverWithSensorFault) {
    drive();
    inject_fault();
    cycle(160);
    EXPECT_TRUE(runtime.snapshot().remote.armed);
    EXPECT_TRUE(runtime.snapshot().remote.motion_enabled);
    EXPECT_FALSE(runtime.snapshot().remote.auto_locked);
    EXPECT_EQ(runtime.snapshot().remote.reason, RemoteReason::None);
    EXPECT_GT(motors.get_commanded_duty(0), 0);
    sample.gamepad_live = true;
    sample.gamepad.leftY = -100;
    sample.gamepad.rightTriggerAnalog = 1023;
    cycle(180);
    EXPECT_EQ(runtime.snapshot().remote.selected_source, ControlSource::Rviz);
    EXPECT_TRUE(runtime.snapshot().remote.motion_enabled);
    EXPECT_GT(motors.get_commanded_duty(0), 0);
}

TEST_F(RuntimeRemoteTest, HealthyOdometryAndFreshAutoCommandCannotRearmWithoutNewArm) {
    drive(true);
    sample.gyro_sample_valid = false;
    cycle(160);
    odom_faulted();
    sample.gyro_sample_valid = true;
    box.command({5, 180, {.1f, 0, 0}, true});
    cycle(180);
    ASSERT_TRUE(runtime.snapshot().odometry.valid);
    odom_faulted();
    box.command({6, 200, {}});
    box.arm(200);
    box.command({8, 200, {.1f, 0, 0}, true});
    cycle(200);
    EXPECT_TRUE(runtime.snapshot().remote.armed);
    EXPECT_TRUE(runtime.snapshot().remote.auto_locked);
    EXPECT_GT(motors.get_commanded_duty(0), 0);
}

TEST_F(RuntimeRemoteTest, ArmQueuedAfterDrainBeforeOdomFaultCannotRearmOnRecovery) {
    drive(true);
    const RemoteInput drained = box.take();
    box.command({5, 145, {}});
    box.arm(146);
    sample.gyro_sample_valid = false;
    sample.encoder_sample_us = 160000;
    runtime.step({160000, 160000, sample, hw, true, false, nullptr, drained});
    runtime.finish({161000});
    odom_faulted();
    sample.gyro_sample_valid = true;
    box.command({7, 180, {.1f, 0, 0}, true});
    cycle(180);
    ASSERT_TRUE(runtime.snapshot().odometry.valid);
    odom_faulted();
    cycle(200);
    odom_faulted();
    box.command({8, 220, {}});
    box.arm(220);
    box.command({10, 220, {.1f, 0, 0}, true});
    cycle(220);
    EXPECT_TRUE(runtime.snapshot().remote.auto_locked);
    EXPECT_GT(motors.get_commanded_duty(0), 0);
}

proximity::Scan obstacle_ahead(float gap_m, uint32_t at_us) {
    // One return gap_m ahead of the footprint nose, on the centre line.
    uint16_t ranges[360] = {};
    ranges[0] = static_cast<uint16_t>(
        (orc_robot_config::footprint_half_length + gap_m - orc_robot_config::lidar_offset_x) * 1000);
    proximity::Scan out;
    proximity::build(ranges, 360, at_us, 1,
                     {orc_robot_config::lidar_offset_x, 0.0f,
                      orc_robot_config::footprint_half_length,
                      orc_robot_config::footprint_half_width},
                     out);
    return out;
}

proximity::Scan obstacle_at(float x_m, float y_m, uint32_t at_us, uint32_t seq) {
    uint16_t ranges[360] = {};
    const float dx = x_m - orc_robot_config::lidar_offset_x;
    const float dy = y_m - orc_robot_config::lidar_offset_y;
    const float lidar_angle = std::atan2(dy, dx) - orc_robot_config::lidar_offset_yaw;
    int slot = static_cast<int>(std::lround(lidar_angle * 180.0f / 3.14159265f));
    slot = (slot % 360 + 360) % 360;
    ranges[slot] = static_cast<uint16_t>(std::lround(std::hypot(dx, dy) * 1000.0f));
    proximity::Scan out;
    proximity::build(ranges, 360, at_us, seq,
        {orc_robot_config::lidar_offset_x, orc_robot_config::lidar_offset_y,
         orc_robot_config::footprint_half_length,
         orc_robot_config::footprint_half_width, orc_robot_config::lidar_offset_yaw}, out);
    return out;
}

TEST_F(RuntimeRemoteTest, ProximityHoldsForwardRemoteMotionButStaysArmed) {
    drive();
    const proximity::Scan near = obstacle_ahead(0.15f, 150000);
    scan = &near;
    box.command({5, 160, {.1f, 0, 0}});
    cycle(160);
    EXPECT_EQ(runtime.snapshot().remote.reason, RemoteReason::ProximityStop);
    EXPECT_TRUE(runtime.snapshot().remote.armed);
    EXPECT_FALSE(runtime.snapshot().remote.motion_enabled);
    expect_stopped();
    box.command({6, 180, {-.1f, 0, 0}});  // backing away is allowed
    cycle(180);
    EXPECT_TRUE(runtime.snapshot().remote.motion_enabled);
    EXPECT_LT(motors.get_commanded_duty(0), 0);
}

TEST_F(RuntimeRemoteTest, ProximityHoldRequiresTwoClearScansForSameDirection) {
    drive();
    proximity::Scan near = obstacle_ahead(0.10f, 150000);
    near.seq = 2;
    scan = &near;
    box.command({5, 160, {.1f, 0, 0}});
    cycle(160);
    EXPECT_FALSE(runtime.snapshot().remote.motion_enabled);
    expect_stopped();

    proximity::Scan clear_one{};
    clear_one.at_us = 180000;
    clear_one.seq = 3;
    clear_one.observed_rays = proximity::Scan::kMaxPoints;
    scan = &clear_one;
    box.command({6, 180, {.1f, 0, 0}});
    cycle(180);
    EXPECT_FALSE(runtime.snapshot().remote.motion_enabled);
    expect_stopped();

    cycle(200);  // Repeated use of the same clear scan is not a second confirmation.
    EXPECT_FALSE(runtime.snapshot().remote.motion_enabled);
    expect_stopped();

    proximity::Scan clear_two{};
    clear_two.at_us = 220000;
    clear_two.seq = 4;
    clear_two.observed_rays = proximity::Scan::kMaxPoints;
    scan = &clear_two;
    box.command({7, 220, {.1f, 0, 0}});
    cycle(220);
    EXPECT_TRUE(runtime.snapshot().remote.motion_enabled);
    EXPECT_GT(motors.get_commanded_duty(0), 0);
}

TEST_F(RuntimeRemoteTest, ProximityHoldAllowsSafeDiagonalEscapeImmediately) {
    drive();
    const proximity::Geometry geometry{
        orc_robot_config::lidar_offset_x, orc_robot_config::lidar_offset_y,
        orc_robot_config::footprint_half_length, orc_robot_config::footprint_half_width,
        orc_robot_config::lidar_offset_yaw};
    const proximity::Scan near = obstacle_at(0.40f, 0.15f, 150000, 4);
    ASSERT_TRUE(proximity::blocks(near, {.1f, 0.0f, 0.0f}, geometry));
    ASSERT_FALSE(proximity::blocks(near, {.1f, -.1f, 0.0f}, geometry));
    scan = &near;
    box.command({5, 160, {.1f, 0.0f, 0.0f}});
    cycle(160);
    EXPECT_FALSE(runtime.snapshot().remote.motion_enabled);
    expect_stopped();

    box.command({6, 180, {.1f, -.1f, 0.0f}});
    cycle(180);
    EXPECT_TRUE(runtime.snapshot().remote.motion_enabled);
    EXPECT_GT(motors.get_commanded_duty(0), 0.0f);
}

TEST_F(RuntimeRemoteTest, Ps4CrossAxisInputStopsIntoWallAndAllowsClearDiagonal) {
    select_ps4();
    const proximity::Scan front_left = obstacle_at(0.40f, 0.15f, 150000, 4);
    scan = &front_left;
    sample.gamepad_live = true;
    sample.gamepad.leftY = 100;
    cycle(160);
    const Ps4MapResult forward = mapper.map_with_details(
        sample.gamepad.leftX, sample.gamepad.leftY, sample.gamepad.rightX);
    EXPECT_GT(forward.twist.vx, 0.0f);
    EXPECT_FLOAT_EQ(forward.twist.vy, 0.0f);
    expect_stopped();

    sample.gamepad.leftX = -100;
    cycle(180);
    const Ps4MapResult diagonal = mapper.map_with_details(
        sample.gamepad.leftX, sample.gamepad.leftY, sample.gamepad.rightX);
    EXPECT_GT(diagonal.twist.vx, 0.0f);
    EXPECT_LT(diagonal.twist.vy, 0.0f);
    EXPECT_FALSE(proximity::blocks(front_left, diagonal.twist, {
        orc_robot_config::lidar_offset_x, orc_robot_config::lidar_offset_y,
        orc_robot_config::footprint_half_length, orc_robot_config::footprint_half_width,
        orc_robot_config::lidar_offset_yaw}));
    EXPECT_GT(std::hypot(motors.get_commanded_duty(0), motors.get_commanded_duty(1)), 0.0f);
}

TEST_F(RuntimeRemoteTest, MissingScanHoldsRemoteMotion) {
    drive(true);
    scan_absent = true;
    box.command({5, 160, {.1f, 0, 0}, true});
    cycle(160);
    EXPECT_TRUE(runtime.snapshot().remote.armed);
    EXPECT_FALSE(runtime.snapshot().remote.motion_enabled);
    EXPECT_TRUE(runtime.snapshot().remote.auto_locked);
    EXPECT_EQ(runtime.snapshot().remote.reason, RemoteReason::ProximityStop);
    expect_stopped();
}

TEST_F(RuntimeRemoteTest, StaleScanStopsSubThresholdNonzeroRemoteCommand) {
    drive();
    scan_absent = true;
    box.command({5, 160, {.004f, 0, 0}});
    cycle(160);
    EXPECT_TRUE(runtime.snapshot().remote.armed);
    EXPECT_FALSE(runtime.snapshot().remote.motion_enabled);
    EXPECT_EQ(runtime.snapshot().remote.reason, RemoteReason::ProximityStop);
    expect_stopped();
}

TEST_F(RuntimeRemoteTest, StaleScanBoundaryIncludes500000ButRejects500001Microseconds) {
    drive();
    proximity::Scan retained{};
    retained.at_us = 140000;
    retained.seq = clear_scan.seq;
    retained.observed_rays = proximity::Scan::kMaxPoints;
    scan = &retained;
    uint32_t seq = 5;
    for (uint32_t ms = 160; ms <= 640; ms += 20) {
        box.command({seq++, ms, {.1f, 0, 0}});
        cycle(ms);
    }
    EXPECT_TRUE(runtime.snapshot().remote.motion_enabled);

    box.command({seq, 640, {.1f, 0, 0}});
    cycle_at_us(640001, 640);
    EXPECT_FALSE(runtime.snapshot().remote.motion_enabled);
    EXPECT_EQ(runtime.snapshot().remote.reason, RemoteReason::ProximityStop);
    expect_stopped();
}

TEST_F(RuntimeRemoteTest, RetainedScanStaysStaleAfterMicrosWrap) {
    drive();
    box.command({5, 160, {}});  // Keep the drive armed and still while LiDAR continues.
    cycle(160);
    box.command({6, 180, {}});
    cycle(180);

    proximity::Scan retained{};
    retained.at_us = 200000;
    retained.seq = clear_scan.seq + 1;
    retained.observed_rays = proximity::Scan::kMaxPoints;
    scan = &retained;
    box.command({7, 200, {}});
    cycle(200);  // The sequence is first observed while the robot is idle.
    ASSERT_TRUE(runtime.snapshot().remote.armed);

    constexpr uint64_t kAfterMicrosWrapMs = 4295168;
    cycle_at_us(200000, kAfterMicrosWrapMs);  // One micros() period later; scan has not changed.
    box.replace_session(42);
    cycle_at_us(220000, kAfterMicrosWrapMs + 20);
    box.command({2, kAfterMicrosWrapMs + 20, {}});
    box.arm(kAfterMicrosWrapMs + 40);
    cycle_at_us(240000, kAfterMicrosWrapMs + 40);
    ASSERT_TRUE(runtime.snapshot().remote.armed);
    box.command({4, kAfterMicrosWrapMs + 60, {.1f, 0, 0}});
    cycle_at_us(260000, kAfterMicrosWrapMs + 60);
    EXPECT_FALSE(runtime.snapshot().remote.motion_enabled);
    EXPECT_EQ(runtime.snapshot().remote.reason, RemoteReason::ProximityStop);
    expect_stopped();
}

TEST_F(RuntimeRemoteTest, FreshScanBlocksPs4MotionTowardObstacle) {
    select_ps4();
    const proximity::Scan near = obstacle_ahead(0.10f, 150000);
    scan = &near;
    sample.gamepad_live = true;
    sample.gamepad.leftY = 100;  // full forward, towards the obstacle
    cycle(160);
    EXPECT_EQ(runtime.snapshot().remote.selected_source, ControlSource::Ps4);
    EXPECT_EQ(runtime.snapshot().ps4_drive_gate, Ps4DriveGate::kProximityHold);
    expect_stopped();
}

TEST_F(RuntimeRemoteTest, FreshScanAllowsPs4MotionAwayFromObstacle) {
    select_ps4();
    const proximity::Scan near = obstacle_ahead(0.10f, 150000);
    scan = &near;
    sample.gamepad_live = true;
    sample.gamepad.leftY = -100;  // reversing away from the obstacle
    cycle(160);
    EXPECT_EQ(runtime.snapshot().remote.selected_source, ControlSource::Ps4);
    EXPECT_EQ(runtime.snapshot().ps4_drive_gate, Ps4DriveGate::kAvailable);
    EXPECT_LT(motors.get_commanded_duty(0), 0);
}

TEST_F(RuntimeRemoteTest, MissingScanBlocksPs4ManualMotion) {
    select_ps4();
    scan_absent = true;
    sample.gamepad_live = true;
    sample.gamepad.leftY = 100;
    cycle(160);
    EXPECT_EQ(runtime.snapshot().remote.selected_source, ControlSource::Ps4);
    EXPECT_EQ(runtime.snapshot().ps4_drive_gate, Ps4DriveGate::kScanMissing);
    expect_stopped();
}

TEST_F(RuntimeRemoteTest, StaleScanBlocksPs4ManualMotion) {
    select_ps4();
    proximity::Scan stale{};
    stale.at_us = 1000;
    stale.observed_rays = proximity::Scan::kMaxPoints;
    stale.seq = 8;
    scan = &stale;
    sample.gamepad_live = true;
    cycle(500);  // Refresh the controller heartbeat with neutral input.
    sample.gamepad.leftY = 100;
    cycle(570);
    EXPECT_EQ(runtime.snapshot().remote.selected_source, ControlSource::Ps4);
    EXPECT_EQ(runtime.snapshot().ps4_drive_gate, Ps4DriveGate::kScanStale);
    expect_stopped();
}

TEST_F(RuntimeRemoteTest, InvalidScanBlocksPs4ManualMotion) {
    select_ps4();
    proximity::Scan invalid{};
    invalid.at_us = 80000;
    invalid.seq = 8;
    scan = &invalid;
    sample.gamepad_live = true;
    sample.gamepad.leftY = 100;
    cycle(160);
    EXPECT_EQ(runtime.snapshot().remote.selected_source, ControlSource::Ps4);
    EXPECT_EQ(runtime.snapshot().ps4_drive_gate, Ps4DriveGate::kScanInvalid);
    expect_stopped();
}

TEST_F(RuntimeRemoteTest, AutoLockSurvivesProximityHoldAndIgnoresPs4Movement) {
    drive(true);
    const proximity::Scan near = obstacle_ahead(0.10f, 150000);
    scan = &near;
    sample.gamepad_live = true;
    sample.gamepad.leftY = 100;
    box.command({5, 160, {.1f, 0, 0}, true});
    cycle(160);
    EXPECT_TRUE(runtime.snapshot().remote.armed);
    EXPECT_TRUE(runtime.snapshot().remote.auto_locked);
    EXPECT_FALSE(runtime.snapshot().remote.motion_enabled);
    EXPECT_EQ(runtime.snapshot().remote.reason, RemoteReason::ProximityStop);
    expect_stopped();
}

TEST_F(RuntimeRemoteTest, CriticalBatteryDisarmsRemoteAndBlocksArming) {
    drive();
    sample.battery_v = 6.5f;
    for (uint32_t ms = 160; ms <= 2200; ms += 20) {
        box.command({ms, ms, {.1f, 0, 0}});
        cycle(ms);
    }
    EXPECT_FALSE(runtime.snapshot().remote.armed);
    EXPECT_EQ(runtime.snapshot().remote.reason, RemoteReason::BatteryLow);
    box.command({3000, 2220, {}});
    box.arm(2220);
    cycle(2220);
    EXPECT_FALSE(runtime.snapshot().remote.armed);
    EXPECT_EQ(runtime.snapshot().remote.reason, RemoteReason::BatteryLow);
}

TEST_F(RuntimeRemoteTest, LowBatteryStopsAutoButNotManualRemote) {
    drive(true);
    sample.battery_v = 7.0f;
    for (uint32_t ms = 160; ms <= 2200; ms += 20) {
        box.command({ms, ms, {.1f, 0, 0}, true});
        cycle(ms);
        if (!runtime.snapshot().remote.armed) break;
    }
    EXPECT_FALSE(runtime.snapshot().remote.armed);
    EXPECT_EQ(runtime.snapshot().remote.reason, RemoteReason::BatteryLow);
    box.command({4000, 2240, {}});
    box.arm(2240);
    box.command({4002, 2240, {.1f, 0, 0}});
    cycle(2240);
    EXPECT_TRUE(runtime.snapshot().remote.armed);
    EXPECT_TRUE(runtime.snapshot().remote.motion_enabled);
}

TEST_F(RuntimeRemoteTest, RvizSourceRemainsAuthoritativeWhenStickBecomesActive) {
    sample.gamepad_live = true;
    sample.gamepad.leftY = -12;
    drive();
    sample.gamepad.leftY = -13;
    cycle(160);
    EXPECT_TRUE(runtime.snapshot().ps4_active);
    EXPECT_EQ(runtime.snapshot().remote.selected_source, ControlSource::Rviz);
    EXPECT_TRUE(runtime.snapshot().remote.armed);
    EXPECT_TRUE(runtime.snapshot().remote.motion_enabled);
    EXPECT_GT(motors.get_commanded_duty(0), 0);
    sample.gamepad_live = false;
    box.command({5, 180, {.1f, 0, 0}});
    cycle(180);
    EXPECT_EQ(runtime.snapshot().remote.selected_source, ControlSource::Rviz);
    EXPECT_TRUE(runtime.snapshot().remote.armed);
    EXPECT_TRUE(runtime.snapshot().remote.motion_enabled);
    EXPECT_GT(motors.get_commanded_duty(0), 0);
}

TEST_F(RuntimeRemoteTest, Ps4SourceNeedsNeutralInputAfterConnectionLoss) {
    select_ps4();
    sample.gamepad.leftY = -100;
    sample.gamepad.rightTriggerAnalog = 1023;
    cycle(100);
    EXPECT_LT(motors.get_commanded_duty(0), 0);

    sample.gamepad_live = false;
    cycle(120);
    expect_stopped();

    sample.gamepad_live = true;
    sample.gamepad_connected = true;
    cycle(140);  // Reconnection with the stick held does not resume motion.
    EXPECT_EQ(runtime.snapshot().ps4_drive_gate, Ps4DriveGate::kAwaitingNeutral);
    expect_stopped();

    sample.gamepad.leftY = 0;
    sample.gamepad.rightTriggerAnalog = 0;
    cycle(160);  // A neutral report clears the recovery latch.
    expect_stopped();

    sample.gamepad.leftY = -100;
    sample.gamepad.rightTriggerAnalog = 1023;
    cycle(180);
    EXPECT_LT(motors.get_commanded_duty(0), 0);
}

TEST_F(RuntimeRemoteTest, RightStickYButtonsAndSmallTriggersCountAsActivity) {
    select_ps4();
    for (unsigned i = 0; i < 5; ++i) {
        const uint32_t ms = 100 + i * 160;
        sample.gamepad_live = true;
        sample.gamepad = {};
        cycle(ms);
        if (i == 0) sample.gamepad.rightY = 13;
        if (i == 1) sample.gamepad.other_button = true;
        if (i == 2) sample.gamepad.circle = true;
        if (i == 3) sample.gamepad.leftTriggerAnalog = 1;
        if (i == 4) sample.gamepad.rightTriggerAnalog = 1;
        cycle(ms + 20);
        EXPECT_TRUE(runtime.snapshot().ps4_active);
        EXPECT_FALSE(runtime.snapshot().remote.armed);
        EXPECT_EQ(runtime.snapshot().remote.selected_source, ControlSource::Ps4);
        expect_stopped();
    }
}

TEST_F(RuntimeRemoteTest, StopOverridesPendingCommandAndLocalActuatorsForThisCycle) {
    drive();
    sample.gamepad_live = true;
    sample.gamepad.leftY = 100;
    sample.gamepad.rightTriggerAnalog = 1023;
    box.stop();
    box.command({6, 160, {.1f, 0, 0}});
    cycle(160);
    expect_stopped();
    EXPECT_FALSE(runtime.snapshot().remote.armed);
    EXPECT_EQ(runtime.snapshot().remote.reason, RemoteReason::OperatorStop);
}

TEST_F(RuntimeRemoteTest, AutoIgnoresSticksCircleTriggersAndOtherButtons) {
    sample.gamepad_live = true;
    drive(true);
    sample.gamepad.leftX = 100;
    sample.gamepad.leftY = -100;
    sample.gamepad.rightX = 100;
    sample.gamepad.rightY = 100;
    sample.gamepad.circle = true;
    sample.gamepad.other_button = true;
    sample.gamepad.leftTriggerAnalog = 1023;
    sample.gamepad.rightTriggerAnalog = 1023;
    cycle(160);
    EXPECT_TRUE(runtime.snapshot().remote.auto_locked);
    EXPECT_TRUE(runtime.snapshot().remote.armed);
    EXPECT_EQ(runtime.snapshot().remote.reason, RemoteReason::None);
    EXPECT_TRUE(runtime.snapshot().ps4_active);
    EXPECT_FLOAT_EQ(runtime.snapshot().teleop.twist.vx, .02f);
    EXPECT_FLOAT_EQ(runtime.snapshot().teleop.twist.vy, 0);
    EXPECT_FLOAT_EQ(runtime.snapshot().teleop.twist.wz, 0);
    EXPECT_GT(motors.get_commanded_duty(0), 0);
    EXPECT_EQ(motors.get_commanded_percent(), 0);
}

TEST_F(RuntimeRemoteTest, LockStopsRunningConveyorAndKeepsBothTriggersDisabled) {
    drive();
    sample.gamepad_live = true;
    sample.gamepad_connected = true;
    sample.gamepad = {};
    cycle(150);  // Clear the PS4 recovery latch with a neutral packet.
    sample.gamepad.rightTriggerAnalog = 1023;
    cycle(160);
    ASSERT_EQ(motors.get_commanded_percent(), 100);
    sample.gamepad = {};
    box.command({5, 300, {}});
    box.arm(300);
    box.command({7, 300, {.1f, 0, 0}, true});
    cycle(300);
    ASSERT_TRUE(runtime.snapshot().remote.auto_locked);
    EXPECT_EQ(motors.get_commanded_percent(), 0);
    sample.gamepad.leftTriggerAnalog = 1023;
    cycle(320);
    EXPECT_EQ(motors.get_commanded_percent(), 0);
    sample.gamepad.leftTriggerAnalog = 0;
    sample.gamepad.rightTriggerAnalog = 1023;
    cycle(340);
    EXPECT_EQ(motors.get_commanded_percent(), 0);
    EXPECT_TRUE(runtime.snapshot().remote.auto_locked);
}

TEST_F(RuntimeRemoteTest, Ps4EStopRequiresNewPacketBeforeManualDrive) {
    sample.gamepad_live = true;
    sample.gamepad_connected = true;
    drive(true);
    const auto writes = driver.writes;
    sample.gamepad.cross = true;
    sample.gamepad.leftY = -100;
    sample.gamepad.rightTriggerAnalog = 1023;
    cycle(160);
    expect_stopped();
    EXPECT_EQ(driver.writes, writes);
    EXPECT_EQ(runtime.snapshot().remote.reason, RemoteReason::Ps4EStop);
    EXPECT_EQ(static_cast<uint8_t>(runtime.snapshot().remote.reason), 10);
    EXPECT_FALSE(runtime.snapshot().remote.armed);
    EXPECT_FALSE(runtime.snapshot().remote.auto_locked);
    EXPECT_TRUE(runtime.snapshot().ps4_active);

    sample.encoder_sample_us = 180000;
    runtime.step({180000, 180000, sample, hw, true});  // replay cached Cross/drive packet
    runtime.finish({181000});
    expect_stopped();
    EXPECT_EQ(motors.get_commanded_percent(), 0);

    sample.gamepad.cross = false;
    cycle(200);  // A held stick is not a fresh motion action after STOP.
    expect_stopped();
    sample.gamepad.leftY = 0;
    sample.gamepad.rightTriggerAnalog = 0;
    cycle(220);  // Neutral PS4 input clears the recovery latch.
    expect_stopped();
    box.set_source(ControlSource::Ps4);
    cycle(240);
    EXPECT_EQ(runtime.snapshot().remote.selected_source, ControlSource::Ps4);
    sample.gamepad.leftY = -100;
    sample.gamepad.rightTriggerAnalog = 1023;
    cycle(260);
    EXPECT_LT(motors.get_commanded_duty(0), 0);
    EXPECT_EQ(motors.get_commanded_percent(), 100);
}

TEST_F(RuntimeRemoteTest, DashboardStopRequiresNewPs4PacketBeforeManualDrive) {
    select_ps4();
    sample.gamepad_live = true;
    sample.gamepad.leftY = -100;
    sample.gamepad.rightTriggerAnalog = 1023;
    box.stop();
    cycle(160);
    expect_stopped();

    sample.encoder_sample_us = 180000;
    runtime.step({180000, 180000, sample, hw, true});  // no new PS4 report
    runtime.finish({181000});
    expect_stopped();
    EXPECT_EQ(motors.get_commanded_percent(), 0);

    sample.gamepad_packet_us = 200000;
    cycle(200);  // A held stick cannot resume motion after the Dashboard STOP.
    expect_stopped();
    sample.gamepad.leftY = 0;
    sample.gamepad.rightTriggerAnalog = 0;
    cycle(220);
    expect_stopped();
    sample.gamepad.leftY = -100;
    sample.gamepad.rightTriggerAnalog = 1023;
    cycle(240);
    EXPECT_LT(motors.get_commanded_duty(0), 0);
    EXPECT_EQ(motors.get_commanded_percent(), 100);
}

TEST_F(RuntimeRemoteTest, CrossHeldAcrossLockNeedsReleaseThenPress) {
    sample.gamepad.cross = true;
    drive(true);
    sample.gamepad_live = true;
    sample.gamepad_connected = true;
    cycle(160);
    ASSERT_TRUE(runtime.snapshot().remote.auto_locked);
    cycle(180);
    EXPECT_TRUE(runtime.snapshot().remote.armed);
    sample.gamepad.cross = false;
    cycle(200);
    sample.gamepad.cross = true;
    cycle(220);
    EXPECT_EQ(runtime.snapshot().remote.reason, RemoteReason::Ps4EStop);
    expect_stopped();
}

TEST_F(RuntimeRemoteTest, StaleCrossDoesNotStopAutoAndReconnectNeedsRelease) {
    sample.gamepad_live = true;
    sample.gamepad_connected = true;
    drive(true);
    sample.gamepad.cross = true;
    sample.gamepad_packet_us = 34999;  // 125001 us old at selection.
    sample.encoder_sample_us = 160000;
    runtime.step({160000, 160000, sample, hw, true});
    runtime.finish({161000});
    ASSERT_TRUE(runtime.snapshot().remote.auto_locked);
    EXPECT_FALSE(runtime.snapshot().ps4_active);
    cycle(180);
    ASSERT_TRUE(runtime.snapshot().remote.auto_locked);
    sample.gamepad.cross = false;
    cycle(200);
    sample.gamepad.cross = true;
    sample.gamepad_packet_us = 95000;  // Exactly 125 ms old is still fresh.
    sample.encoder_sample_us = 220000;
    runtime.step({220000, 220000, sample, hw, true});
    runtime.finish({221000});
    EXPECT_EQ(runtime.snapshot().remote.reason, RemoteReason::Ps4EStop);
    expect_stopped();
}

TEST_F(RuntimeRemoteTest, BriefDisconnectInvalidatesCrossReleaseHistory) {
    sample.gamepad_live = true;
    sample.gamepad_connected = true;
    drive(true);
    sample.gamepad_connected = false;
    sample.gamepad_packet_us = 140000;  // Cached release is still fresh.
    sample.encoder_sample_us = 160000;
    proximity::Scan clear{};
    clear.at_us = 160000;
    clear.seq = 1;
    clear.observed_rays = proximity::Scan::kMaxPoints;
    runtime.step({160000, 160000, sample, hw, true, false, nullptr,
                  RemoteInput{}, nullptr, &clear});
    runtime.finish({161000});
    ASSERT_TRUE(runtime.snapshot().remote.auto_locked);
    sample.gamepad_connected = true;
    sample.gamepad.cross = true;
    cycle(180);
    ASSERT_TRUE(runtime.snapshot().remote.auto_locked);
    EXPECT_EQ(runtime.snapshot().remote.reason, RemoteReason::None);
    sample.gamepad.cross = false;
    cycle(200);
    sample.gamepad.cross = true;
    cycle(220);
    EXPECT_EQ(runtime.snapshot().remote.reason, RemoteReason::Ps4EStop);
    expect_stopped();
}

TEST_F(RuntimeRemoteTest, Ps4CrossStopsManualAndRequiresNeutralBeforeNewMotion) {
    select_ps4();
    sample.gamepad_live = true;
    sample.gamepad.cross = true;
    sample.gamepad.leftY = -100;
    cycle(160);
    EXPECT_EQ(runtime.snapshot().remote.reason, RemoteReason::Ps4EStop);
    expect_stopped();
    sample.gamepad.cross = false;
    sample.gamepad.leftY = 0;
    cycle(180);
    expect_stopped();
    sample.gamepad.leftY = -100;
    cycle(200);
    EXPECT_LT(motors.get_commanded_duty(0), 0);
    EXPECT_TRUE(runtime.snapshot().ps4_active);
}

TEST_F(RuntimeRemoteTest, StaleAutoCommandGivesThePs4BackAt200Ms) {
    sample.gamepad_live = true;
    drive(true);
    sample.gamepad.leftY = -100;
    cycle(339);
    ASSERT_TRUE(runtime.snapshot().remote.auto_locked);
    EXPECT_GT(motors.get_commanded_duty(0), 0);
    cycle(340);
    EXPECT_FALSE(runtime.snapshot().remote.auto_locked);
    EXPECT_EQ(runtime.snapshot().remote.selected_source, ControlSource::Rviz);
    expect_stopped();
}

TEST_F(RuntimeRemoteTest, LateFaultsClearTheAutoLockBeforePublication) {
    drive(true);
    ASSERT_TRUE(runtime.snapshot().remote.auto_locked);
    runtime.finish({160000, 1});
    interlocked();
}

TEST_F(RuntimeRemoteTest, DriverIoLossRevokesLease) {
    drive();
    hw.motor_driver_io_ok = false;
    cycle(160);
    interlocked();
    hw.motor_driver_io_ok = true;
    cycle(180);
    expect_stopped();
}

TEST_F(RuntimeRemoteTest, MissingWatchdogRevokesLease) {
    drive();
    cycle(160, false);
    interlocked();
}

TEST_F(RuntimeRemoteTest, FeedFailureRevokesLeaseBeforePublication) {
    drive();
    runtime.watchdog_failure(142000);
    interlocked();
}

TEST_F(RuntimeRemoteTest, HeartbeatStallRevokesLeaseEvenWithFreshCommand) {
    drive();
    box.command({5, 390, {.1f, 0, 0}});
    cycle(390);
    interlocked();
}

TEST_F(RuntimeRemoteTest, LateWakeRevokesLease) {
    drive();
    cycle(160, true, true);
    interlocked();
}

TEST_F(RuntimeRemoteTest, DeadlineDuringSelectionPreventsNextMotorWrite) {
    drive();
    const auto writes = driver.writes;
    static unsigned clock_reads;
    clock_reads = 0;
    runtime.step({160000, 160000, sample, hw, true, false,
                  []() -> uint32_t { return ++clock_reads == 1 ? 160000 : 180000; }, box.take()});
    interlocked();
    EXPECT_EQ(driver.writes, writes);
}

TEST_F(RuntimeRemoteTest, WriteOverrunRevokesLeaseBeforePublication) {
    drive();
    runtime.finish({160000, 1});
    interlocked();
}

TEST_F(RuntimeRemoteTest, ArmQueuedDuringAFailedCycleCannotRearmOnRecovery) {
    drive();
    box.command({5, 145, {}});
    box.arm(146);
    runtime.finish({160000, 1});
    interlocked();
    cycle(165);
    expect_stopped();
    EXPECT_FALSE(runtime.snapshot().remote.armed);
    box.arm(170);
    cycle(180);
    EXPECT_TRUE(runtime.snapshot().remote.armed);
}

TEST_F(RuntimeRemoteTest, MotorWriteFailureRevokesLeaseBeforePublication) {
    drive();
    driver.fail_write = true;
    cycle(160);
    interlocked();
}

TEST_F(RuntimeRemoteTest, CalibrationAndDiagnosticImagesRejectArm) {
    for (bool diagnostic : {false, true}) {
        RuntimeController locked(motors, motors, control, odometry, mapper, diagnostic, diagnostic);
        locked.begin(100000);
        box.replace_session(1);
        locked.step({100000, 100000, sample, hw, true, false, nullptr, box.take()});
        box.command({2, 120, {}});
        box.arm(120);
        box.command({4, 120, {.1f, 0, 0}});
        locked.step({120000, 120000, sample, hw, true, false, nullptr, box.take()});
        expect_stopped();
        EXPECT_FALSE(locked.snapshot().remote.armed);
        EXPECT_EQ(locked.snapshot().remote.reason, RemoteReason::Interlock);
    }
}
}  // namespace
