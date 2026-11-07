#include <gtest/gtest.h>

#include "control_loop/runtime_state.h"

TEST(RuntimeStateTest, DiagnosticTakesPriority) {
    RuntimeStateMachine state;

    EXPECT_EQ(state.update(true, true, true, true), RuntimeState::kDiagnostic);
    EXPECT_STREQ(runtime_state_name(state.state()), "diagnostic");
}
TEST(RuntimeStateTest, MissingDriveMeasurementsLockTheRuntime) {
    RuntimeStateMachine state;

    EXPECT_EQ(state.update(false, false, true, true),
              RuntimeState::kCalibrationLocked);
    EXPECT_STREQ(runtime_state_name(state.state()), "calibration-locked");
}

TEST(RuntimeStateTest, ConnectedNeutralRobotIsReady) {
    RuntimeStateMachine state;

    EXPECT_EQ(state.update(false, true, true, false), RuntimeState::kReady);
}

TEST(RuntimeStateTest, NonZeroLiveCommandIsDriving) {
    RuntimeStateMachine state;

    EXPECT_EQ(state.update(false, true, true, true), RuntimeState::kDriving);
}

TEST(RuntimeStateTest, LostConnectionIsFaultDisconnected) {
    RuntimeStateMachine state;

    EXPECT_EQ(state.update(false, true, false, false),
              RuntimeState::kFaultDisconnected);
    EXPECT_STREQ(runtime_state_name(state.state()), "fault/disconnected");
}

TEST(RuntimeStateTest, DeviceFaultIsObservableWithoutPretendingOdometryIsReady) {
    RuntimeStateMachine state;
    RuntimeHealth health;
    health.motor_driver_ready = true;
    health.ps4_connected = true;
    health.imu_ready = false;
    health.odometry_degraded = true;

    EXPECT_EQ(state.update(false, true, health, false), RuntimeState::kReady);
    EXPECT_EQ(state.fault(), RuntimeFault::kImuUnavailable);
    EXPECT_STREQ(runtime_fault_name(state.fault()), "imu-unavailable");
}

TEST(RuntimeStateTest, MotorDriverFaultTakesPriorityAndImpliesStop) {
    RuntimeStateMachine state;
    RuntimeHealth health;
    health.motor_driver_ready = false;
    health.ps4_connected = true;
    health.imu_ready = true;

    EXPECT_EQ(state.update(false, true, health, true),
              RuntimeState::kFaultDisconnected);
    EXPECT_EQ(state.fault(), RuntimeFault::kMotorDriver);
}

TEST(RuntimeStateTest, ExpiredHeartbeatForcesFaultState) {
    RuntimeStateMachine state;
    RuntimeHealth health;
    health.motor_driver_ready = true;
    health.ps4_connected = true;
    health.imu_ready = true;
    health.heartbeat_alive = false;

    EXPECT_EQ(state.update(false, true, health, true),
              RuntimeState::kFaultDisconnected);
    EXPECT_EQ(state.fault(), RuntimeFault::kHeartbeatExpired);
}

TEST(RuntimeStateTest, MissingControlWatchdogLocksTheDrive) {
    RuntimeStateMachine state;
    RuntimeHealth health;
    health.motor_driver_ready = true;
    health.ps4_connected = true;
    health.imu_ready = true;
    health.control_watchdog_ready = false;

    EXPECT_EQ(state.update(false, true, health, true),
              RuntimeState::kFaultDisconnected);
    EXPECT_EQ(state.fault(), RuntimeFault::kControlWatchdogUnavailable);
}
