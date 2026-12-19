// Copyright 2026 Truong Dong Duy
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "control_loop/control_loop.h"
#include "drivers/interfaces.h"
#include "hardware_map.h"
#include "mecanum/mecanum.h"
#include "teleop/ps4_mapper.h"

// The failsafe is the reason this class exists, and every case below drives it
// with an injected clock rather than a real one.  A test that has to sleep for
// half a second to prove a half-second timeout gets skipped the first time
// somebody is in a hurry.

namespace {

constexpr float kLx = 0.22f;   // simulation geometry, see robot_params.yaml
constexpr float kLy = 0.23f;
constexpr float kMaxWheel = 1.0f;

class ControlLoopTest : public ::testing::Test {
protected:
    ControlLoopTest()
        : kinematics_(kLx, kLy),
          loop_(motors_, kinematics_, kMaxWheel, /*hardware_measured=*/true) {}

    void SetUp() override { loop_.set_agent_connected(true); }

    // True when every wheel has been commanded to zero.
    bool wheels_stopped() const {
        for (int i = 0; i < 4; ++i) {
            if (motors_.get_commanded_duty(i) != 0.0f) {
                return false;
            }
        }
        return true;
    }

    FakeMotors motors_;
    MecanumKinematics kinematics_;
    ControlLoop loop_;
};

class FaultInjectingMotors final : public IMotors {
public:
    bool set_velocity(int motor_id, float duty) override {
        ++set_calls;
        if (set_calls == fail_on_set_call) return false;
        duty_[motor_id] = duty;
        return true;
    }

    float get_commanded_duty(int motor_id) const override {
        return duty_[motor_id];
    }

    bool stop_all() override {
        ++stop_calls;
        if (fail_stop) return false;
        for (float& duty : duty_) duty = 0.0f;
        return true;
    }

    int fail_on_set_call = -1;
    int set_calls = 0;
    int stop_calls = 0;
    bool fail_stop = false;

private:
    float duty_[4] = {0.0f, 0.0f, 0.0f, 0.0f};
};

TEST_F(ControlLoopTest, RefusesToDriveBeforeAnyCommand) {
    EXPECT_EQ(loop_.update(0), StopReason::kNeverCommanded);
    EXPECT_TRUE(wheels_stopped());
}

TEST_F(ControlLoopTest, FollowsFreshCommand) {
    loop_.on_command({0.30f, 0.0f, 0.0f}, 1000);
    EXPECT_EQ(loop_.update(1000), StopReason::kNone);

    // Pure forward: all four wheels turn the same direction.
    for (int i = 0; i < 4; ++i) {
        EXPECT_GT(motors_.get_commanded_duty(i), 0.0f) << "wheel " << i;
    }
}

TEST_F(ControlLoopTest, Ps4DirectionsMatchBenchFeedbackRelativeToForward) {
    struct DirectionCase {
        const char* name;
        int left_x;
        int left_y;
        int right_x;
        float duties[4];  // Logical FL, FR, RL, RR; positive is verified forward.
    };
    const DirectionCase cases[] = {
        {"forward", 0, 100, 0, {1, 1, 1, 1}},
        {"reverse", 0, -100, 0, {-1, -1, -1, -1}},
        // The receiver reports leftX > 0 with the stick pushed left. These
        // duties are unchanged by the 2026-11-20 lateral sign correction.
        {"right", -100, 0, 0, {1, -1, -1, 1}},
        {"left", 100, 0, 0, {-1, 1, 1, -1}},
        {"forward-right", -100, 100, 0, {1, 0, 0, 1}},
        {"forward-left", 100, 100, 0, {0, 1, 1, 0}},
        {"reverse-right", -100, -100, 0, {0, -1, -1, 0}},
        {"reverse-left", 100, -100, 0, {-1, 0, 0, -1}},
        {"yaw-left", 0, 0, -100, {-1, 1, -1, 1}},
        {"yaw-right", 0, 0, 100, {1, -1, 1, -1}},
    };
    Ps4Mapper mapper;
    FakeMotors motors;
    ControlLoop loop(motors, kinematics_, 0.35f, /*hardware_measured=*/true);
    loop.set_agent_connected(true);
    for (const DirectionCase& input : cases) {
        SCOPED_TRACE(input.name);
        loop.on_command(mapper.map(input.left_x, input.left_y, input.right_x), 1000);
        ASSERT_EQ(loop.update(1000), StopReason::kNone);
        for (int i = 0; i < 4; ++i) {
            EXPECT_NEAR(motors.get_commanded_duty(i), input.duties[i], 1e-6f);
        }
    }
}

TEST_F(ControlLoopTest, FollowsCombinedPs4CommandWithinWheelDutyLimits) {
    constexpr float kMaxLinear = 0.35f;
    Ps4Mapper mapper;
    const TwistCmd mapped = mapper.map(-100, 100, -100);
    FakeMotors mapped_motors;
    ControlLoop mapped_loop(mapped_motors, kinematics_, kMaxLinear,
                            /*hardware_measured=*/true);
    mapped_loop.set_agent_connected(true);
    mapped_loop.on_command(mapped, 1000);
    const WheelVelocities raw = kinematics_.inverse_kinematics(mapped);
    const float peak = std::fmax(
        std::fmax(std::fabs(raw.v0), std::fabs(raw.v1)),
        std::fmax(std::fabs(raw.v2), std::fabs(raw.v3)));

    EXPECT_EQ(mapped_loop.update(1000), StopReason::kNone);
    for (int i = 0; i < 4; ++i) {
        const float raw_wheel = i == 0 ? raw.v0 : i == 1 ? raw.v1 :
                                i == 2 ? raw.v2 : raw.v3;
        EXPECT_LE(std::fabs(mapped_motors.get_commanded_duty(i)), 1.0f);
        EXPECT_NEAR(mapped_motors.get_commanded_duty(i), raw_wheel / peak,
                    1e-6f);
    }
    const WheelVelocities commanded_wheels{
        mapped_motors.get_commanded_duty(0) * kMaxLinear,
        mapped_motors.get_commanded_duty(1) * kMaxLinear,
        mapped_motors.get_commanded_duty(2) * kMaxLinear,
        mapped_motors.get_commanded_duty(3) * kMaxLinear};
    const TwistCmd recovered = kinematics_.forward_kinematics(commanded_wheels);
    const float scale = kMaxLinear / peak;
    EXPECT_NEAR(recovered.vx, mapped.vx * scale, 1e-6f);
    EXPECT_NEAR(recovered.vy, mapped.vy * scale, 1e-6f);
    EXPECT_NEAR(recovered.wz, mapped.wz * scale, 1e-6f);
}

TEST_F(ControlLoopTest, BenchProfilePreservesRemoteDutyAndCombinedTwistDesaturation) {
    struct DutyCase {
        TwistCmd twist;
        float duties[4];
    };
    // Hand-calculated using Lx + Ly = 0.45 and the original 0.35 reference.
    const DutyCase cases[] = {
        {{.10f, 0, 0}, {.285714286f, .285714286f, .285714286f, .285714286f}},
        {{.06f, .08f, .30f}, {-.442857143f, .785714286f, .014285714f, .328571429f}},
        {{.40f, .30f, 1.20f}, {-.354838710f, 1.0f, .129032258f, .516129032f}},
    };
    FakeMotors motors;
    ControlLoop loop(motors, kinematics_, orc_profile::kWheelDutyReferenceMps, true);
    loop.set_agent_connected(true);
    for (const auto& input : cases) {
        loop.on_command(input.twist, 1000);
        ASSERT_EQ(loop.update(1000), StopReason::kNone);
        for (int i = 0; i < 4; ++i) {
            EXPECT_NEAR(motors.get_commanded_duty(i), input.duties[i], 1e-6f);
        }
    }
}

TEST_F(ControlLoopTest, WheelVelocityLoopBuildsBoundedEffortFromLowSpeedStall) {
    WheelVelocityLoopConfig config;
    config.enabled = true;
    config.kp = 0.8f;
    config.ki = 0.5f;
    config.kd = 0.0f;
    config.max_correction_duty = 0.5f;
    config.max_duty_slew_per_second = 0.5f;
    config.stall_timeout_us = 300000;
    loop_.set_wheel_velocity_loop(config);
    loop_.set_measured_rear_wheel_speeds(0.0f, 0.0f, true);
    loop_.on_command({0.05f, 0.0f, 0.0f}, 1000);

    ASSERT_EQ(loop_.update(1000), StopReason::kNone);
    const float first_duty = motors_.get_commanded_duty(2);
    for (uint32_t t = 21000; t <= 101000; t += 20000) {
        loop_.set_measured_rear_wheel_speeds(0.0f, 0.0f, true);
        ASSERT_EQ(loop_.update(t), StopReason::kNone);
    }
    EXPECT_GT(motors_.get_commanded_duty(2), first_duty);
    EXPECT_LE(std::fabs(motors_.get_commanded_duty(2)), 1.0f);

    loop_.set_measured_rear_wheel_speeds(0.0f, 0.0f, true);
    EXPECT_EQ(loop_.update(321000), StopReason::kWheelStall);
    EXPECT_TRUE(wheels_stopped());
    // Repeated nonzero commands cannot restart a latched stall.
    loop_.on_command({0.05f, 0.0f, 0.0f}, 322000);
    EXPECT_EQ(loop_.update(322000), StopReason::kWheelStall);
    EXPECT_TRUE(wheels_stopped());
}

TEST_F(ControlLoopTest, EachWheelUsesItsOwnRisingDutyLimit) {
    WheelVelocityLoopConfig config;
    config.enabled = true;
    config.max_duty_rise_per_second = {{0.2f, 0.3f, 0.4f, 0.5f}};
    loop_.set_wheel_velocity_loop(config);
    loop_.set_measured_rear_wheel_speeds(0.0f, 0.0f, true);
    loop_.on_command({1.0f, 0.0f, 0.0f}, 1000);
    ASSERT_EQ(loop_.update(1000), StopReason::kNone);
    const float expected[4] = {0.004f, 0.006f, 0.008f, 0.010f};
    for (int wheel = 0; wheel < 4; ++wheel) {
        EXPECT_NEAR(motors_.get_commanded_duty(wheel), expected[wheel], 1e-5f);
    }
    loop_.on_command({0.0f, 0.0f, 0.0f}, 21000);
    ASSERT_EQ(loop_.update(21000), StopReason::kNone);
    EXPECT_TRUE(wheels_stopped());
}

TEST_F(ControlLoopTest, FrontDutyRisesWithRearPiButNeutralAndTimeoutStopImmediately) {
    WheelVelocityLoopConfig config;
    config.enabled = true;
    config.max_duty_slew_per_second = 0.5f;
    loop_.set_wheel_velocity_loop(config);
    loop_.set_measured_rear_wheel_speeds(0.0f, 0.0f, true);
    loop_.on_command({1.0f, 0.0f, 0.0f}, 1000);
    ASSERT_EQ(loop_.update(1000), StopReason::kNone);
    EXPECT_NEAR(motors_.get_commanded_duty(0), 0.01f, 1e-5f);
    EXPECT_NEAR(motors_.get_commanded_duty(1), 0.01f, 1e-5f);
    ASSERT_EQ(loop_.update(21000), StopReason::kNone);
    EXPECT_NEAR(motors_.get_commanded_duty(0), 0.02f, 1e-5f);
    loop_.on_command({0.005f, 0.0f, 0.0f}, 41000);
    ASSERT_EQ(loop_.update(41000), StopReason::kNone);
    EXPECT_NEAR(motors_.get_commanded_duty(0), 0.005f, 1e-5f);
    loop_.on_command({0.0f, 0.0f, 0.0f}, 61000);
    ASSERT_EQ(loop_.update(61000), StopReason::kNone);
    EXPECT_TRUE(wheels_stopped());
    loop_.on_command({-1.0f, 0.0f, 0.0f}, 81000);
    ASSERT_EQ(loop_.update(81000), StopReason::kNone);
    EXPECT_NEAR(motors_.get_commanded_duty(0), -0.01f, 1e-5f);
    EXPECT_EQ(loop_.update(1081000), StopReason::kCommandTimeout);
    EXPECT_TRUE(wheels_stopped());
}

TEST_F(ControlLoopTest, MixedCommandKeepsWheelRatiosWhileRampingUp) {
    WheelVelocityLoopConfig config;
    config.enabled = true;
    loop_.set_wheel_velocity_loop(config);
    loop_.set_measured_rear_wheel_speeds(0, 0, true);
    loop_.on_command({0.20f, 0.10f, 0}, 1000);
    for (uint32_t t = 1000; t <= 101000; t += 20000) {
        ASSERT_EQ(loop_.update(t), StopReason::kNone);
    }
    // 0.1 : 0.3 : 0.3 : 0.1 at 0.5 duty/s for 120 ms.
    const float expected[] = {0.02f, 0.06f, 0.06f, 0.02f};
    for (int i = 0; i < 4; ++i) {
        EXPECT_NEAR(motors_.get_commanded_duty(i), expected[i], 1e-5f);
    }
}

TEST_F(ControlLoopTest, AllWheelsRespectStartupCapUntilBothDrivenRearsMove) {
    WheelVelocityLoopConfig config;
    config.enabled = true;
    config.startup_duty_cap = 0.10f;
    loop_.set_wheel_velocity_loop(config);
    loop_.on_command({0, 0.8f, 0}, 1000);
    loop_.set_measured_rear_wheel_speeds(0.8f, 0, true);
    for (uint32_t t = 1000; t <= 401000; t += 20000) {
        ASSERT_EQ(loop_.update(t), StopReason::kNone);
    }
    const float expected[] = {-0.10f, 0.10f, 0.10f, -0.10f};
    for (int i = 0; i < 4; ++i) {
        EXPECT_NEAR(motors_.get_commanded_duty(i), expected[i], 1e-5f);
    }
    loop_.set_measured_rear_wheel_speeds(0.8f, -0.8f, true);
    ASSERT_EQ(loop_.update(421000), StopReason::kNone);
    for (int i = 0; i < 4; ++i) {
        EXPECT_NEAR(std::fabs(motors_.get_commanded_duty(i)), 0.11f, 1e-5f);
    }
}

TEST_F(ControlLoopTest, ReducingSpeedDoesNotLeaveRearWheelsDrivingAtPreviousDuty) {
    WheelVelocityLoopConfig config;
    config.enabled = true;
    loop_.set_wheel_velocity_loop(config);
    loop_.set_measured_rear_wheel_speeds(-0.8f, -0.8f, true);
    loop_.on_command({-0.8f, 0, 0}, 1000);
    for (uint32_t t = 1000; t <= 401000; t += 20000) {
        ASSERT_EQ(loop_.update(t), StopReason::kNone);
    }
    loop_.on_command({-0.05f, 0, 0}, 421000);
    ASSERT_EQ(loop_.update(421000), StopReason::kNone);
    for (int i = 0; i < 4; ++i) {
        EXPECT_NEAR(motors_.get_commanded_duty(i), -0.05f, 1e-5f);
    }
}

TEST_F(ControlLoopTest, DiagonalIdleWheelDoesNotAccumulateStallTime) {
    WheelVelocityLoopConfig config;
    config.enabled = true;
    config.stall_timeout_us = 60000;
    loop_.set_wheel_velocity_loop(config);
    loop_.set_measured_rear_wheel_speeds(0.2f, 0, true);
    loop_.on_command({0.2f, 0, 0}, 1000);
    ASSERT_EQ(loop_.update(1000), StopReason::kNone);
    loop_.on_command({0.1f, 0.1f, 0}, 21000);
    for (uint32_t t = 21000; t <= 81000; t += 20000) {
        ASSERT_EQ(loop_.update(t), StopReason::kNone);
        EXPECT_FLOAT_EQ(motors_.get_commanded_duty(3), 0);
    }
    loop_.on_command({0.2f, 0, 0}, 101000);
    ASSERT_EQ(loop_.update(101000), StopReason::kNone);
    EXPECT_GT(motors_.get_commanded_duty(3), 0);
    EXPECT_EQ(loop_.update(161000), StopReason::kWheelStall);
    EXPECT_TRUE(wheels_stopped());
}

TEST_F(ControlLoopTest, NearDiagonalResidualBelowMotorResolutionCannotTriggerStartupBoost) {
    WheelVelocityLoopConfig config;
    config.enabled = true;
    config.kp = 0.8f;
    config.stall_timeout_us = 60000;
    loop_.set_wheel_velocity_loop(config);
    loop_.set_measured_rear_wheel_speeds(0.199f, 0, true);
    loop_.on_command({0.1f, 0.099f, 0}, 1000);
    for (uint32_t t = 1000; t <= 101000; t += 20000) {
        ASSERT_EQ(loop_.update(t), StopReason::kNone);
        EXPECT_FLOAT_EQ(motors_.get_commanded_duty(0), 0);
        EXPECT_FLOAT_EQ(motors_.get_commanded_duty(3), 0);
        EXPECT_GT(motors_.get_commanded_duty(2), 0);
    }
}

TEST_F(ControlLoopTest, WheelVelocityLoopStopsImmediatelyWhenEncoderFeedbackIsLost) {
    WheelVelocityLoopConfig config;
    config.enabled = true;
    loop_.set_wheel_velocity_loop(config);
    loop_.set_measured_rear_wheel_speeds(0.0f, 0.0f, true);
    loop_.on_command({0.05f, 0.0f, 0.0f}, 1000);
    ASSERT_EQ(loop_.update(1000), StopReason::kNone);

    loop_.set_measured_rear_wheel_speeds(0.0f, 0.0f, false);
    EXPECT_EQ(loop_.update(21000), StopReason::kEncoderFeedbackLost);
    EXPECT_TRUE(wheels_stopped());
    loop_.set_measured_rear_wheel_speeds(0.0f, 0.0f, true);
    loop_.on_command({0.05f, 0.0f, 0.0f}, 41000);
    EXPECT_EQ(loop_.update(41000), StopReason::kEncoderFeedbackLost);

    // A zero command explicitly clears the fault; only a later fresh command
    // can begin a new controlled start.
    loop_.on_command({0.0f, 0.0f, 0.0f}, 61000);
    ASSERT_EQ(loop_.update(61000), StopReason::kNone);
    loop_.on_command({0.05f, 0.0f, 0.0f}, 81000);
    EXPECT_EQ(loop_.update(81000), StopReason::kNone);
}

TEST_F(ControlLoopTest, GuardGeneratedZeroDoesNotClearLatchedFault) {
    WheelVelocityLoopConfig config;
    config.enabled = true;
    loop_.set_wheel_velocity_loop(config);
    loop_.set_measured_rear_wheel_speeds(0.0f, 0.0f, false);
    loop_.on_command({0.05f, 0, 0}, 1000);
    EXPECT_EQ(loop_.update(1000), StopReason::kEncoderFeedbackLost);
    loop_.set_measured_rear_wheel_speeds(0, 0, true);
    loop_.on_command({0, 0, 0}, 21000, 1, false);
    EXPECT_EQ(loop_.update(21000), StopReason::kEncoderFeedbackLost);
    loop_.on_command({0, 0, 0}, 41000, 1, true);
    EXPECT_EQ(loop_.update(41000), StopReason::kNone);
}

TEST_F(ControlLoopTest, RearDutyNeverOpposesWheelSetpointAndSmallRequestsAreControlled) {
    WheelVelocityLoopConfig config;
    config.enabled = true;
    config.kp = 0.8f;
    config.ki = 0.5f;
    loop_.set_wheel_velocity_loop(config);
    loop_.set_measured_rear_wheel_speeds(0.25f, 0.25f, true);
    loop_.on_command({0.02f, 0, 0}, 1000);
    ASSERT_EQ(loop_.update(1000), StopReason::kNone);
    EXPECT_GE(motors_.get_commanded_duty(2), 0.0f);
    EXPECT_GE(motors_.get_commanded_duty(3), 0.0f);
}

TEST_F(ControlLoopTest, StartupDutyCapBoundsHighFeedforwardUntilWheelMotion) {
    WheelVelocityLoopConfig config;
    config.enabled = true;
    config.kp = 0.8f;
    config.ki = 0.5f;
    config.max_duty_slew_per_second = 0.5f;
    config.stall_timeout_us = 1500000;
    config.startup_duty_cap = 0.30f;
    loop_.set_wheel_velocity_loop(config);
    loop_.on_command({0.30f, 0, 0}, 1000);

    for (uint32_t t = 1000; t <= 801000; t += 20000) {
        loop_.on_command({0.30f, 0, 0}, t);
        loop_.set_measured_rear_wheel_speeds(0, 0, true);
        ASSERT_EQ(loop_.update(t), StopReason::kNone);
        EXPECT_LE(std::fabs(motors_.get_commanded_duty(2)), 0.30f);
        EXPECT_LE(std::fabs(motors_.get_commanded_duty(3)), 0.30f);
    }
    EXPECT_NEAR(motors_.get_commanded_duty(2), 0.30f, 0.02f);

    loop_.set_measured_rear_wheel_speeds(0.30f, 0.30f, true);
    loop_.on_command({0.30f, 0, 0}, 821000);
    ASSERT_EQ(loop_.update(821000), StopReason::kNone);
    EXPECT_GT(motors_.get_commanded_duty(2), 0.30f);
    EXPECT_GT(motors_.get_commanded_duty(3), 0.30f);
}

TEST_F(ControlLoopTest, LowSpeedStartupRampsToCapThenLatchesAStall) {
    WheelVelocityLoopConfig config;
    config.enabled = true;
    config.kp = 0.8f;
    config.ki = 0.5f;
    config.max_duty_slew_per_second = 0.5f;
    config.stall_timeout_us = 1500000;
    config.startup_duty_cap = 0.30f;
    loop_.set_wheel_velocity_loop(config);
    loop_.set_measured_rear_wheel_speeds(0.0f, 0.0f, true);

    float first_duty = 0.0f;
    for (uint32_t t = 1000; t < 1501000; t += 20000) {
        loop_.on_command({0.02f, 0, 0}, t);
        ASSERT_EQ(loop_.update(t), StopReason::kNone);
        const float duty = motors_.get_commanded_duty(2);
        if (t == 1000) first_duty = duty;
        EXPECT_LE(std::fabs(duty), 0.30f);
    }
    EXPECT_GT(motors_.get_commanded_duty(2), first_duty);
    EXPECT_NEAR(motors_.get_commanded_duty(2), 0.30f, 0.02f);

    loop_.on_command({0.02f, 0, 0}, 1501000);
    EXPECT_EQ(loop_.update(1501000), StopReason::kWheelStall);
    EXPECT_TRUE(wheels_stopped());
    loop_.on_command({0.02f, 0, 0}, 1521000);
    EXPECT_EQ(loop_.update(1521000), StopReason::kWheelStall);
    EXPECT_TRUE(wheels_stopped());
}

TEST_F(ControlLoopTest, WheelVelocityLoopResetsOnStopAndStartsAgainOnlyWithFreshCommand) {
    WheelVelocityLoopConfig config;
    config.enabled = true;
    config.kp = 0.8f;
    config.ki = 0.5f;
    config.max_duty_slew_per_second = 0.5f;
    loop_.set_wheel_velocity_loop(config);
    loop_.set_measured_rear_wheel_speeds(0.0f, 0.0f, true);
    loop_.on_command({0.05f, 0.0f, 0.0f}, 1000);
    ASSERT_EQ(loop_.update(1000), StopReason::kNone);
    loop_.on_command({0.0f, 0.0f, 0.0f}, 21000);
    ASSERT_EQ(loop_.update(21000), StopReason::kNone);
    EXPECT_TRUE(wheels_stopped());

    loop_.on_command({0.05f, 0.0f, 0.0f}, 41000);
    ASSERT_EQ(loop_.update(41000), StopReason::kNone);
    EXPECT_LE(motors_.get_commanded_duty(2), 0.02f);
}

TEST_F(ControlLoopTest, WheelVelocityLoopResetsOnSourceChangeAndRejectsBadConfiguration) {
    WheelVelocityLoopConfig config;
    config.enabled = true;
    config.kp = 0.8f;
    config.ki = 0.5f;
    config.max_duty_slew_per_second = 0.5f;
    loop_.set_wheel_velocity_loop(config);
    loop_.set_measured_rear_wheel_speeds(0.0f, 0.0f, true);
    loop_.on_command({0.05f, 0.0f, 0.0f}, 1000, /*PS4=*/1);
    ASSERT_EQ(loop_.update(1000), StopReason::kNone);
    loop_.set_measured_rear_wheel_speeds(0.0f, 0.0f, true);
    loop_.on_command({0.05f, 0.0f, 0.0f}, 21000, /*ROS 2=*/0);
    ASSERT_EQ(loop_.update(21000), StopReason::kNone);
    EXPECT_LE(motors_.get_commanded_duty(2), 0.02f);

    config.max_duty_slew_per_second = 0.0f;
    loop_.set_wheel_velocity_loop(config);
    loop_.on_command({0.05f, 0.0f, 0.0f}, 41000, /*ROS 2=*/0);
    EXPECT_EQ(loop_.update(41000), StopReason::kInvalidWheelControlConfig);
    EXPECT_TRUE(wheels_stopped());
}

TEST_F(ControlLoopTest, HoldsCommandJustInsideTheLease) {
    loop_.on_command({0.30f, 0.0f, 0.0f}, 1000);
    // One microsecond short of the timeout is still a live command.
    EXPECT_EQ(loop_.update(1000 + ControlLoop::kCommandTimeoutUs - 1),
              StopReason::kNone);
    EXPECT_FALSE(wheels_stopped());
}

TEST_F(ControlLoopTest, StopsWhenCommandLeaseExpires) {
    loop_.on_command({0.30f, 0.0f, 0.0f}, 1000);
    ASSERT_EQ(loop_.update(1000), StopReason::kNone);

    EXPECT_EQ(loop_.update(1000 + ControlLoop::kCommandTimeoutUs),
              StopReason::kCommandTimeout);
    EXPECT_TRUE(wheels_stopped());
}

TEST_F(ControlLoopTest, RecoversWhenCommandsResume) {
    loop_.on_command({0.30f, 0.0f, 0.0f}, 1000);
    ASSERT_EQ(loop_.update(1000 + ControlLoop::kCommandTimeoutUs),
              StopReason::kCommandTimeout);

    // A stale lease must not latch: a new command re-arms the drivetrain.
    loop_.on_command({0.30f, 0.0f, 0.0f}, 2000000);
    EXPECT_EQ(loop_.update(2000000), StopReason::kNone);
    EXPECT_FALSE(wheels_stopped());
}

TEST_F(ControlLoopTest, StopsImmediatelyWhenAgentDisconnects) {
    loop_.on_command({0.30f, 0.0f, 0.0f}, 1000);
    ASSERT_EQ(loop_.update(1000), StopReason::kNone);

    // Losing the agent does not wait for the lease to run out.
    loop_.set_agent_connected(false);
    EXPECT_EQ(loop_.update(1001), StopReason::kAgentDisconnected);
    EXPECT_TRUE(wheels_stopped());
}

TEST_F(ControlLoopTest, RefusesToDriveWithUnmeasuredHardware) {
    FakeMotors motors;
    MecanumKinematics kinematics(kLx, kLy);
    ControlLoop loop(motors, kinematics, kMaxWheel, /*hardware_measured=*/false);
    loop.set_agent_connected(true);
    loop.on_command({0.30f, 0.0f, 0.0f}, 1000);

    // Sentinel geometry outranks a perfectly valid command.
    EXPECT_EQ(loop.update(1000), StopReason::kHardwareNotMeasured);
    for (int i = 0; i < 4; ++i) {
        EXPECT_EQ(motors.get_commanded_duty(i), 0.0f);
    }
}

TEST_F(ControlLoopTest, LeaseSurvivesMicrosecondCounterWraparound) {
    // esp_timer's 32-bit microsecond view wraps roughly every 71 minutes. A
    // signed comparison here would read the wrap as a huge elapsed time and
    // brake the robot mid-drive, which is exactly the kind of fault that only
    // shows up an hour into a demo.
    const uint32_t before_wrap = 0xFFFFFF00u;
    loop_.on_command({0.30f, 0.0f, 0.0f}, before_wrap);

    const uint32_t after_wrap = before_wrap + 1000;  // wraps past zero
    EXPECT_EQ(loop_.update(after_wrap), StopReason::kNone);
    EXPECT_FALSE(wheels_stopped());

    EXPECT_EQ(loop_.update(before_wrap + ControlLoop::kCommandTimeoutUs),
              StopReason::kCommandTimeout);
}

TEST_F(ControlLoopTest, SaturatesLargeTwistBeforeReachingMotors) {
    // A twist far beyond what the drivetrain can do must clamp, not alias into
    // a different motion by overflowing one wheel and not another.
    loop_.on_command({50.0f, 0.0f, 0.0f}, 1000);
    ASSERT_EQ(loop_.update(1000), StopReason::kNone);

    for (int i = 0; i < 4; ++i) {
        EXPECT_LE(motors_.get_commanded_duty(i), 1.0f) << "wheel " << i;
        EXPECT_GE(motors_.get_commanded_duty(i), -1.0f) << "wheel " << i;
    }
}

TEST_F(ControlLoopTest, RejectsNonFiniteTwistWithoutPartialWritesAndNeedsNewCommand) {
    FaultInjectingMotors motors;
    ControlLoop loop(motors, kinematics_, kMaxWheel, /*hardware_measured=*/true);
    loop.set_agent_connected(true);
    loop.on_command({0.30f, 0.0f, 0.0f}, 1000);
    ASSERT_EQ(loop.update(1000), StopReason::kNone);
    ASSERT_EQ(motors.set_calls, 4);

    const float invalid_values[] = {
        std::numeric_limits<float>::quiet_NaN(),
        std::numeric_limits<float>::infinity(),
        -std::numeric_limits<float>::infinity(),
    };
    int stop_calls = 0;
    uint32_t now_us = 1001;
    for (float value : invalid_values) {
        const TwistCmd invalid_twists[] = {
            {value, 0.0f, 0.0f},
            {0.0f, value, 0.0f},
            {0.0f, 0.0f, value},
        };
        for (const TwistCmd& invalid : invalid_twists) {
            loop.on_command(invalid, now_us);
            EXPECT_EQ(loop.update(now_us), StopReason::kInvalidCommand);
            EXPECT_EQ(motors.set_calls, 4);
            EXPECT_EQ(motors.stop_calls, ++stop_calls);
            for (int wheel = 0; wheel < 4; ++wheel) {
                EXPECT_FLOAT_EQ(motors.get_commanded_duty(wheel), 0.0f);
            }
            ++now_us;
        }
    }

    loop.on_command({0.30f, 0.0f, 0.0f}, now_us);
    EXPECT_EQ(loop.update(now_us), StopReason::kNone);
    EXPECT_EQ(motors.set_calls, 8);
}

TEST_F(ControlLoopTest, RejectsFiniteTwistWhoseInverseKinematicsOverflows) {
    const float largest = std::numeric_limits<float>::max();
    const TwistCmd finite_but_overflowing{largest, largest, 0.0f};
    ASSERT_TRUE(twist_is_finite(finite_but_overflowing));

    FaultInjectingMotors motors;
    ControlLoop loop(motors, kinematics_, kMaxWheel, /*hardware_measured=*/true);
    loop.set_agent_connected(true);
    loop.on_command(finite_but_overflowing, 1000);

    EXPECT_EQ(loop.update(1000), StopReason::kInvalidCommand);
    EXPECT_EQ(motors.set_calls, 0);
    EXPECT_EQ(motors.stop_calls, 1);
    for (int wheel = 0; wheel < 4; ++wheel) {
        EXPECT_FLOAT_EQ(motors.get_commanded_duty(wheel), 0.0f);
    }
}

TEST_F(ControlLoopTest, InvalidCommandStopFailureReportsMotorIoFailure) {
    FaultInjectingMotors motors;
    motors.fail_stop = true;
    ControlLoop loop(motors, kinematics_, kMaxWheel, /*hardware_measured=*/true);
    loop.set_agent_connected(true);
    loop.on_command({std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f},
                    1000);

    EXPECT_EQ(loop.update(1000), StopReason::kMotorIoFailure);
    EXPECT_EQ(motors.set_calls, 0);
    EXPECT_EQ(motors.stop_calls, 1);
}

TEST_F(ControlLoopTest, InvalidWheelSpeedConfigurationReportsUnmeasuredHardware) {
    const float invalid_limits[] = {
        0.0f,
        -1.0f,
        std::numeric_limits<float>::quiet_NaN(),
        std::numeric_limits<float>::infinity(),
    };

    for (float max_wheel_velocity : invalid_limits) {
        SCOPED_TRACE(max_wheel_velocity);
        FakeMotors motors;
        ControlLoop loop(motors, kinematics_, max_wheel_velocity,
                         /*hardware_measured=*/true);
        loop.set_agent_connected(true);
        loop.on_command({0.30f, 0.0f, 0.0f}, 1000);

        EXPECT_EQ(loop.update(1000), StopReason::kHardwareNotMeasured);
        for (int wheel = 0; wheel < 4; ++wheel) {
            EXPECT_FLOAT_EQ(motors.get_commanded_duty(wheel), 0.0f);
        }
    }
}

TEST_F(ControlLoopTest, InvalidKinematicsGeometryReportsUnmeasuredHardware) {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float largest = std::numeric_limits<float>::max();
    const struct {
        float lx;
        float ly;
    } invalid_geometry[] = {
        {0.0f, 0.0f},
        {-0.1f, 0.5f},
        {0.5f, -0.1f},
        {nan, 0.5f},
        {0.5f, nan},
        {largest, largest},  // Finite sides whose cached sum overflows.
    };

    for (const auto& dimensions : invalid_geometry) {
        SCOPED_TRACE(::testing::Message() << "Lx=" << dimensions.lx
                                          << ", Ly=" << dimensions.ly);
        FakeMotors motors;
        MecanumKinematics kinematics(dimensions.lx, dimensions.ly);
        ControlLoop loop(motors, kinematics, kMaxWheel,
                         /*hardware_measured=*/true);
        loop.set_agent_connected(true);
        loop.on_command({0.30f, 0.0f, 0.0f}, 1000);

        EXPECT_EQ(loop.update(1000), StopReason::kHardwareNotMeasured);
        for (int wheel = 0; wheel < 4; ++wheel) {
            EXPECT_FLOAT_EQ(motors.get_commanded_duty(wheel), 0.0f);
        }
    }

    // The contract permits a zero half-span on either axis as long as the
    // total kinematic scale remains positive.
    FakeMotors motors;
    MecanumKinematics one_zero_axis(0.0f, kLy);
    ControlLoop loop(motors, one_zero_axis, kMaxWheel,
                     /*hardware_measured=*/true);
    loop.set_agent_connected(true);
    loop.on_command({0.30f, 0.0f, 0.0f}, 1000);
    EXPECT_EQ(loop.update(1000), StopReason::kNone);
}

TEST_F(ControlLoopTest, DesaturatesCombinedCommandWithOneUniformScale) {
    const TwistCmd command{2.0f, 1.0f, 1.0f};
    const WheelVelocities raw = kinematics_.inverse_kinematics(command);
    const float peak = std::fmax(
        std::fmax(std::fabs(raw.v0), std::fabs(raw.v1)),
        std::fmax(std::fabs(raw.v2), std::fabs(raw.v3)));

    loop_.on_command(command, 1000);
    ASSERT_EQ(loop_.update(1000), StopReason::kNone);

    for (int i = 0; i < 4; ++i) {
        const float raw_wheel = i == 0 ? raw.v0 : i == 1 ? raw.v1 :
                                i == 2 ? raw.v2 : raw.v3;
        EXPECT_NEAR(motors_.get_commanded_duty(i), raw_wheel / peak, 1e-6f)
            << "wheel " << i;
        EXPECT_LE(std::fabs(motors_.get_commanded_duty(i)), 1.0f)
            << "wheel " << i;
    }
}

TEST_F(ControlLoopTest, CanonicalPositiveYawUsesObservedLeftTurnMixer) {
    loop_.on_command({0.0f, 0.0f, 1.0f}, 1000);
    ASSERT_EQ(loop_.update(1000), StopReason::kNone);

    EXPECT_LT(motors_.get_commanded_duty(0), 0.0f);
    EXPECT_GT(motors_.get_commanded_duty(1), 0.0f);
    EXPECT_LT(motors_.get_commanded_duty(2), 0.0f);
    EXPECT_GT(motors_.get_commanded_duty(3), 0.0f);
}

TEST(ControlLoopIoFailureTest, StopsInTheSameCycleAndDoesNotWriteLaterWheels) {
    FaultInjectingMotors motors;
    motors.fail_on_set_call = 3;
    MecanumKinematics kinematics(kLx, kLy);
    ControlLoop loop(motors, kinematics, kMaxWheel, true);
    loop.set_agent_connected(true);
    loop.on_command({0.30f, 0.0f, 0.0f}, 1000);

    EXPECT_EQ(loop.update(1000), StopReason::kMotorIoFailure);
    EXPECT_EQ(motors.set_calls, 3);
    EXPECT_EQ(motors.stop_calls, 1);
    for (int wheel = 0; wheel < 4; ++wheel) {
        EXPECT_FLOAT_EQ(motors.get_commanded_duty(wheel), 0.0f);
    }
}

TEST(ControlLoopIoFailureTest, FailedFailsafeStopBecomesMotorIoFailure) {
    FaultInjectingMotors motors;
    MecanumKinematics kinematics(kLx, kLy);
    ControlLoop loop(motors, kinematics, kMaxWheel, true);
    loop.set_agent_connected(false);
    motors.fail_stop = true;

    EXPECT_EQ(loop.update(1000), StopReason::kMotorIoFailure);
    EXPECT_EQ(motors.stop_calls, 1);
}

}  // namespace

namespace {

class DriveTuningTest : public ::testing::Test {
protected:
    MecanumKinematics kinematics{0.085f, 0.120f, 0.03f};
};

TEST(MotorFeedforwardTest, DisabledIsIdentity) {
    MotorFeedforward ff;
    EXPECT_FLOAT_EQ(ff.apply(0, 0.29f), 0.29f);
    EXPECT_FLOAT_EQ(ff.apply(3, -0.5f), -0.5f);
}

TEST(MotorFeedforwardTest, LiftsSmallDutiesOutOfTheDeadbandAndScalesPerWheel) {
    MotorFeedforward ff;
    ff.enabled = true;
    ff.deadband[0] = 0.2f;
    ff.gain[1] = 1.1f;
    EXPECT_FLOAT_EQ(ff.apply(0, 0.0f), 0.0f);           // stop stays stop
    EXPECT_NEAR(ff.apply(0, 0.25f), 0.2f + 0.8f * 0.25f, 1e-6f);
    EXPECT_NEAR(ff.apply(0, -0.25f), -(0.2f + 0.8f * 0.25f), 1e-6f);
    EXPECT_NEAR(ff.apply(1, 0.5f), 0.55f, 1e-6f);
    EXPECT_FLOAT_EQ(ff.apply(1, 1.0f), 1.0f);           // clamped
}

TEST(MotorFeedforwardTest, EffectiveSlopeGainCompensatesDifferentDeadbands) {
    const float slope[4] = {1.0f, 1.5f, 0.8f, 1.2f};
    const float deadband[4] = {0.10f, 0.20f, 0.05f, 0.15f};
    float effective_slope[4] = {};
    float slowest = 1e9f;
    for (int i = 0; i < 4; ++i) {
        effective_slope[i] = slope[i] * (1.0f - deadband[i]);
        if (effective_slope[i] < slowest) slowest = effective_slope[i];
    }

    MotorFeedforward ff;
    ff.enabled = true;
    for (int i = 0; i < 4; ++i) {
        ff.deadband[i] = deadband[i];
        ff.gain[i] = slowest / effective_slope[i];
    }
    constexpr float command = 0.5f;
    for (int i = 0; i < 4; ++i) {
        const float measured_speed = slope[i] * (ff.apply(i, command) - deadband[i]);
        EXPECT_NEAR(measured_speed, slowest * command, 1e-6f);
    }
}

TEST_F(DriveTuningTest, FeedforwardChangesOnlyTheWrittenDuty) {
    FakeMotors motors;
    ControlLoop loop(motors, kinematics, 0.35f, true);
    MotorFeedforward ff;
    ff.enabled = true;
    ff.deadband[0] = ff.deadband[1] = ff.deadband[2] = ff.deadband[3] = 0.1f;
    loop.set_feedforward(ff);
    loop.set_agent_connected(true);
    loop.on_command({0.1f, 0, 0}, 1000);
    ASSERT_EQ(loop.update(1000), StopReason::kNone);
    const float plain = 0.1f / 0.35f;
    EXPECT_NEAR(motors.get_commanded_duty(0), 0.1f + 0.9f * plain, 1e-5f);
}

TEST_F(DriveTuningTest, YawLoopDisabledIgnoresTheGyro) {
    FakeMotors motors;
    ControlLoop loop(motors, kinematics, 0.35f, true);
    loop.set_agent_connected(true);
    loop.set_measured_yaw_rate(0.5f, true);
    loop.on_command({0.1f, 0, 0}, 1000);
    loop.update(1000);
    loop.on_command({0.1f, 0, 0}, 21000);
    loop.update(21000);
    EXPECT_NEAR(motors.get_commanded_duty(0), motors.get_commanded_duty(1), 1e-6f);
}

TEST_F(DriveTuningTest, YawLoopCountersMeasuredDriftWhileDrivingStraight) {
    FakeMotors motors;
    ControlLoop loop(motors, kinematics, 0.35f, true);
    loop.set_yaw_rate_loop({true, 1.0f, 0.0f, 0.0f, 0.3f});
    loop.set_agent_connected(true);
    loop.set_measured_yaw_rate(0.1f, true);  // drifting CCW
    loop.on_command({0.1f, 0, 0}, 1000);
    loop.update(1000);                        // first cycle: no dt yet
    loop.on_command({0.1f, 0, 0}, 21000);
    loop.update(21000);
    // A CW correction (wz < 0) speeds the left wheels up: v0 = vx - s*wz.
    EXPECT_GT(motors.get_commanded_duty(0), motors.get_commanded_duty(1));
}

TEST_F(DriveTuningTest, YawLoopPausesOnInvalidGyroAndWhenStopped) {
    FakeMotors motors;
    ControlLoop loop(motors, kinematics, 0.35f, true);
    loop.set_yaw_rate_loop({true, 1.0f, 0.0f, 0.0f, 0.3f});
    loop.set_agent_connected(true);
    loop.set_measured_yaw_rate(0.1f, false);
    loop.on_command({0.1f, 0, 0}, 1000);
    loop.update(1000);
    loop.on_command({0.1f, 0, 0}, 21000);
    loop.update(21000);
    EXPECT_NEAR(motors.get_commanded_duty(0), motors.get_commanded_duty(1), 1e-6f);
    loop.set_measured_yaw_rate(0.1f, true);
    loop.on_command({0, 0, 0}, 41000);
    loop.update(41000);
    EXPECT_FLOAT_EQ(motors.get_commanded_duty(0), 0.0f);  // zero command stays zero
}

TEST_F(DriveTuningTest, YawCorrectionIsClamped) {
    FakeMotors motors;
    ControlLoop loop(motors, kinematics, 0.35f, true);
    loop.set_yaw_rate_loop({true, 100.0f, 0.0f, 0.0f, 0.3f});
    loop.set_agent_connected(true);
    loop.set_measured_yaw_rate(1.0f, true);
    loop.on_command({0, 0, 0.0001f}, 1000);
    loop.update(1000);
    loop.on_command({0, 0, 0.0001f}, 21000);
    loop.update(21000);
    const float scale = 0.085f + 0.120f;
    EXPECT_NEAR(motors.get_commanded_duty(1), scale * (0.0001f - 0.3f) / 0.35f, 1e-4f);
}

}  // namespace
