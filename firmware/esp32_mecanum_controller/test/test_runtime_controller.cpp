#include <gtest/gtest.h>

#include <deque>

#include "control_loop/runtime_controller.h"
#include "motor_command_adapter.h"

namespace {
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

class Events : public IGestureEventSource {
public:
    bool receive(GestureEvent& out) override {
        ++receives;
        if (refill) {
            out = {received_at_us, GestureEvent::kCommand, 1};
            return true;
        }
        if (queue.empty()) return false;
        out = queue.front();
        queue.pop_front();
        return true;
    }
    uint32_t take_stop_requests() override {
        const uint32_t result = flags;
        flags = 0;
        return result;
    }
    void camera(uint32_t now) {
        queue.push_back({now, GestureEvent::kCameraMode, 0});
        queue.push_back({now, GestureEvent::kArm, 0});
        queue.push_back({now, GestureEvent::kCommand, 1});
    }
    std::deque<GestureEvent> queue;
    uint32_t flags = 0;
    unsigned receives = 0;
    bool refill = false;
    uint32_t received_at_us = 0;
};

class RuntimeControllerTest : public ::testing::Test {
protected:
    RuntimeControllerTest()
        : motors(driver), kinematics(0.085f, 0.120f, 0.03f),
          control(motors, kinematics, 0.35f, true),
          odometry(OdometryCalibration{0.085f, 0.120f, 0.03f, 1498.0f,
                                       1, 1, 1, 0.0f, true, 3.0f, 8.0f}),
          runtime(motors, motors, control, odometry, mapper, gesture, true, false) {
        runtime.begin(100000);
        hw.motor_driver_ready = true;
        hw.motor_driver_io_ok = true;
        hw.ps4_receiver_ready = true;
        hw.imu_ready = true;
        sample.encoder_sample_valid = true;
        sample.gyro_sample_valid = true;
        sample.battery_v = 12.0f;
    }
    void tick(uint32_t now, bool ps4 = false) {
        sample.gamepad_live = ps4;
        sample.gamepad_packet_us = now;
        sample.encoder_sample_us = now;
        runtime.step(ControlCycleInput{now, now + 1000, sample, hw, true}, events);
        runtime.finish(ControlCycleEnd{now + 2000, 0});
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
    GestureLease gesture;
    RuntimeController runtime;
    Events events;
    OrcHardwareStatus hw{};
    OrcHardwareSample sample{};
};

TEST_F(RuntimeControllerTest, CameraEventsApplyBeforeMotorUpdateAndPs4Preempts) {
    events.camera(100000);
    tick(100000);
    EXPECT_TRUE(gesture.armed());
    EXPECT_EQ(runtime.snapshot().state, RuntimeState::kDriving);
    EXPECT_GT(motors.get_commanded_duty(0), 0.0f);
    EXPECT_FLOAT_EQ(runtime.snapshot().teleop.twist.vx, GestureLease::kMaxLinearMps);
    sample.gamepad.leftY = -100;
    tick(120000, true);
    EXPECT_FALSE(gesture.armed());
    EXPECT_EQ(gesture.mode(), GestureLease::ControlMode::kPs4);
    EXPECT_LT(motors.get_commanded_duty(0), 0.0f);
}

TEST_F(RuntimeControllerTest, StopBypassesQueuedCameraCommandsAndPreservesMode) {
    events.camera(100000);
    tick(100000);
    events.camera(120000);
    events.flags = IGestureEventSource::kStopRequested;
    tick(120000);
    expect_stopped();
    EXPECT_FALSE(gesture.armed());
    EXPECT_EQ(gesture.mode(), GestureLease::ControlMode::kCamera);
    EXPECT_TRUE(events.queue.empty());
}

TEST_F(RuntimeControllerTest, OverflowForcesPs4AndBoundedDrainEvenWithProducer) {
    events.camera(100000);
    tick(100000);
    events.refill = true;
    events.received_at_us = 120000;
    events.receives = 0;
    events.flags = IGestureEventSource::kStopRequested | IGestureEventSource::kPs4Requested;
    tick(120000);
    expect_stopped();
    EXPECT_EQ(gesture.mode(), GestureLease::ControlMode::kPs4);
    EXPECT_EQ(events.receives, IGestureEventSource::kCapacity);
}

TEST_F(RuntimeControllerTest, NormalQueueProcessingIsBoundedWithContinuousProducer) {
    events.camera(100000);
    tick(100000);
    events.refill = true;
    events.received_at_us = 120000;
    events.receives = 0;
    tick(120000);
    EXPECT_EQ(events.receives, IGestureEventSource::kCapacity);
    EXPECT_TRUE(gesture.armed());
}

TEST_F(RuntimeControllerTest, ExpiredQueueEventsCannotArmOrRefreshLease) {
    events.camera(100000);
    tick(100000);
    for (uint32_t now = 120000; now < 600000; now += 20000) tick(now);
    events.camera(100000);
    tick(600000);
    expect_stopped();
    EXPECT_FALSE(gesture.armed());
}

TEST_F(RuntimeControllerTest, QueuedCommandRetainsOriginalLeaseTime) {
    events.camera(100000);
    tick(100000);
    for (uint32_t now = 120000; now < 580000; now += 20000) tick(now);
    events.queue.push_back({100000, GestureEvent::kCommand, 1});
    tick(580000);
    EXPECT_TRUE(gesture.armed());
    EXPECT_EQ(gesture.last_command_us(), 100000u);
    tick(600000);
    expect_stopped();
    EXPECT_FALSE(gesture.armed());
}

TEST_F(RuntimeControllerTest, CommandAfterLeaseGapCannotRearm) {
    events.camera(100000);
    tick(100000);
    for (uint32_t now = 120000; now < 600000; now += 20000) tick(now);
    events.queue.push_back({600000, GestureEvent::kCommand, 1});
    tick(600000);
    expect_stopped();
    EXPECT_FALSE(gesture.armed());
}

TEST_F(RuntimeControllerTest, QueueDelayAllowsCommandReceivedBeforeLeaseExpiry) {
    events.camera(100000);
    tick(100000);
    for (uint32_t now = 120000; now < 600000; now += 20000) tick(now);
    events.queue.push_back({599000, GestureEvent::kCommand, 1});
    tick(600000);
    EXPECT_TRUE(gesture.armed());
    EXPECT_EQ(gesture.last_command_us(), 599000u);
    EXPECT_EQ(runtime.snapshot().state, RuntimeState::kDriving);
}

uint32_t clock_after_enqueue() { return 102000; }

TEST_F(RuntimeControllerTest, EventEnqueuedDuringDrainUsesFreshClock) {
    events.camera(101500);  // Received after the cycle's initial time stamp.
    runtime.step(ControlCycleInput{100000, 101000, sample, hw, true, false, clock_after_enqueue}, events);
    EXPECT_TRUE(gesture.armed());
    EXPECT_EQ(runtime.snapshot().state, RuntimeState::kDriving);
}

TEST_F(RuntimeControllerTest, MissingWatchdogRegistrationBlocksAllActuation) {
    events.camera(100000);
    sample.gamepad_live = true;
    sample.gamepad_packet_us = 100000;
    sample.gamepad.leftY = 100;
    sample.gamepad.rightTriggerAnalog = 1023;
    runtime.step(ControlCycleInput{100000, 101000, sample, hw, false}, events);
    expect_stopped();
    EXPECT_EQ(driver.writes, 0u);
    EXPECT_FALSE(gesture.armed());
    EXPECT_EQ(runtime.snapshot().fault, RuntimeFault::kControlWatchdogUnavailable);
}

TEST_F(RuntimeControllerTest, Ps4PacketAgeUsesCurrentTimeAfterPolling) {
    sample.gamepad_live = true;
    sample.gamepad.leftY = 100;
    sample.gamepad.rightTriggerAnalog = 1023;
    sample.gamepad_packet_us = 0;
    runtime.begin(126000);
    runtime.step(ControlCycleInput{126000, 127000, sample, hw, true}, events);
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
    runtime.step(ControlCycleInput{100000, 120000, sample, hw, true}, events);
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
                             gesture, false, false);
    locked.begin(100000);
    sample.gamepad_live = true;
    sample.gamepad_packet_us = 100000;
    locked.step(ControlCycleInput{100000, 120000, sample, hw, true}, events);
    locked.finish(ControlCycleEnd{121000, 1});
    EXPECT_EQ(locked.snapshot().fault, RuntimeFault::kCalibration);
    EXPECT_FALSE(locked.snapshot().control_deadline_ok);
    EXPECT_EQ(locked.snapshot().control_deadline_misses, 1u);

    sample.gamepad_packet_us = 140000;
    sample.encoder_sample_us = 140000;
    locked.step(ControlCycleInput{140000, 141000, sample, hw, true}, events);
    locked.finish(ControlCycleEnd{142000, 0});
    EXPECT_EQ(locked.snapshot().fault, RuntimeFault::kCalibration);
    EXPECT_TRUE(locked.snapshot().control_deadline_ok);
    EXPECT_EQ(locked.snapshot().control_deadline_misses, 1u);
}

uint32_t late_clock() { return 120000; }

TEST_F(RuntimeControllerTest, ClockIsRecheckedBeforeWritingMotors) {
    events.camera(100000);
    runtime.step(ControlCycleInput{100000, 101000, sample, hw, true, false, late_clock}, events);
    expect_stopped();
    EXPECT_EQ(driver.writes, 0u);
    EXPECT_FALSE(gesture.armed());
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

TEST_F(RuntimeControllerTest, TaskStallDisarmsCameraRatherThanReplayingIt) {
    events.camera(100000);
    tick(100000);
    events.camera(360000);
    tick(360000);
    expect_stopped();
    EXPECT_FALSE(gesture.armed());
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
    runtime.step(ControlCycleInput{100000, 101000, sample, hw, true}, events);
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
    runtime.step(ControlCycleInput{100000, 101000, sample, hw, true}, events);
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
                             gesture, false, false);
    locked.begin(100000);
    sample.gamepad_live = true;
    sample.gamepad_packet_us = 100000;
    sample.gamepad.leftY = 100;
    sample.gamepad.rightTriggerAnalog = 1023;
    locked.step(ControlCycleInput{100000, 101000, sample, hw, true}, events);
    EXPECT_FLOAT_EQ(motors.get_commanded_duty(0), 0.0f);
    EXPECT_EQ(motors.get_commanded_percent(), 100);
    EXPECT_EQ(locked.snapshot().state, RuntimeState::kCalibrationLocked);
}

TEST_F(RuntimeControllerTest, DiagnosticImageNeverAppliesQueuedActuation) {
    RuntimeController diagnostic(motors, motors, control, odometry, mapper,
                                 gesture, true, true);
    diagnostic.begin(100000);
    events.camera(100000);
    sample.gamepad_live = true;
    sample.gamepad_packet_us = 100000;
    sample.gamepad.leftY = 100;
    sample.gamepad.rightTriggerAnalog = 1023;
    diagnostic.step(ControlCycleInput{100000, 101000, sample, hw, true}, events);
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
}  // namespace
