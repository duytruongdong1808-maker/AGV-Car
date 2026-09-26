#include <gtest/gtest.h>

#include "control_loop/control_loop.h"
#include "mecanum/mecanum.h"
#include "teleop/conveyor_control.h"

namespace {

class FakeConveyor final : public IConveyor {
public:
    bool set_percent(int percent) override {
        ++set_calls;
        commanded_percent = percent;
        return true;
    }

    bool stop() override {
        ++stop_calls;
        commanded_percent = 0;
        return true;
    }

    int get_commanded_percent() const override { return commanded_percent; }

    int set_calls = 0;
    int stop_calls = 0;
    int commanded_percent = 0;
};

ConveyorInterlocks live_interlocks() {
    ConveyorInterlocks interlocks;
    interlocks.ps4_live = true;
    interlocks.motor_driver_ready = true;
    interlocks.motor_driver_io_ok = true;
    interlocks.heartbeat_alive = true;
    interlocks.loop_watchdog_ready = true;
    return interlocks;
}

void expect_interlock_stops(const ConveyorInterlocks& interlocks) {
    FakeConveyor conveyor;
    Ps4Mapper mapper;
    ConveyorControl control(conveyor, mapper);

    ASSERT_TRUE(control.update(100, live_interlocks()));
    ASSERT_EQ(conveyor.commanded_percent, 100);
    ASSERT_TRUE(control.update(100, interlocks));
    EXPECT_EQ(conveyor.commanded_percent, 0);
    EXPECT_EQ(conveyor.stop_calls, 1);
}

TEST(ConveyorControlTest, MapsRightYWithTwelvePercentDeadzoneAndSignedRange) {
    Ps4Mapper mapper;

    EXPECT_EQ(mapper.map_conveyor_percent(0), 0);
    EXPECT_EQ(mapper.map_conveyor_percent(12), 0);
    EXPECT_EQ(mapper.map_conveyor_percent(-12), 0);
    EXPECT_EQ(mapper.map_conveyor_percent(13), 1);
    EXPECT_EQ(mapper.map_conveyor_percent(-13), -1);
    EXPECT_EQ(mapper.map_conveyor_percent(100), 100);
    EXPECT_EQ(mapper.map_conveyor_percent(-100), -100);
    EXPECT_EQ(mapper.map_conveyor_percent(150), 100);
    EXPECT_EQ(mapper.map_conveyor_percent(-150), -100);
}

TEST(ConveyorControlTest, NeutralInputStopsM3) {
    FakeConveyor conveyor;
    Ps4Mapper mapper;
    ConveyorControl control(conveyor, mapper);
    const ConveyorInterlocks interlocks = live_interlocks();

    ASSERT_TRUE(control.update(75, interlocks));
    ASSERT_EQ(conveyor.commanded_percent, 72);
    ASSERT_TRUE(control.update(0, interlocks));
    EXPECT_EQ(conveyor.commanded_percent, 0);
    EXPECT_EQ(conveyor.stop_calls, 1);
}

TEST(ConveyorControlTest, DisconnectStalePacketDriverFaultHeartbeatWatchdogAndDiagnosticStop) {
    const ConveyorInterlocks live = live_interlocks();

    ConveyorInterlocks disconnected = live;
    disconnected.ps4_live = false;
    expect_interlock_stops(disconnected);

    ConveyorInterlocks driver_missing = live;
    driver_missing.motor_driver_ready = false;
    expect_interlock_stops(driver_missing);

    ConveyorInterlocks driver_io_failure = live;
    driver_io_failure.motor_driver_io_ok = false;
    expect_interlock_stops(driver_io_failure);

    ConveyorInterlocks driver_fault = live;
    driver_fault.motor_io_faulted = true;
    expect_interlock_stops(driver_fault);

    ConveyorInterlocks heartbeat_expired = live;
    heartbeat_expired.heartbeat_alive = false;
    expect_interlock_stops(heartbeat_expired);

    ConveyorInterlocks watchdog_failed = live;
    watchdog_failed.loop_watchdog_ready = false;
    expect_interlock_stops(watchdog_failed);

    ConveyorInterlocks diagnostic_mode = live;
    diagnostic_mode.diagnostic_mode = true;
    expect_interlock_stops(diagnostic_mode);
}

TEST(ConveyorControlTest, DriveCalibrationLockDoesNotDisableM3) {
    FakeMotors wheels;
    MecanumKinematics kinematics(0.22f, 0.23f);
    ControlLoop wheel_loop(wheels, kinematics, 1.0f,
                           /*hardware_measured=*/false);
    wheel_loop.set_agent_connected(true);
    wheel_loop.on_command({0.3f, 0.0f, 0.0f}, 1000);
    EXPECT_EQ(wheel_loop.update(1000), StopReason::kHardwareNotMeasured);

    FakeConveyor conveyor;
    Ps4Mapper mapper;
    ConveyorControl conveyor_control(conveyor, mapper);
    EXPECT_TRUE(conveyor_control.update(100, live_interlocks()));
    EXPECT_EQ(conveyor.commanded_percent, 100);
}

}  // namespace
