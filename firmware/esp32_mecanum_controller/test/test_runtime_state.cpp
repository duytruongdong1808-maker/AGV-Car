#include <gtest/gtest.h>

#include "runtime_state.h"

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
