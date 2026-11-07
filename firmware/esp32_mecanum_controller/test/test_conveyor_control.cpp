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
        return set_succeeds;
    }

    bool stop() override {
        ++stop_calls;
        commanded_percent = 0;
        return stop_succeeds;
    }

    int get_commanded_percent() const override { return commanded_percent; }

    int set_calls = 0;
    int stop_calls = 0;
    int commanded_percent = 0;
    bool set_succeeds = true;
    bool stop_succeeds = true;
};

ConveyorInterlocks live_interlocks() {
    ConveyorInterlocks interlocks;
    interlocks.ps4_live = true;
    interlocks.motor_driver_ready = true;
    interlocks.motor_driver_io_ok = true;
    interlocks.heartbeat_alive = true;
    interlocks.control_watchdog_ready = true;
    return interlocks;
}

void expect_interlock_stops(const ConveyorInterlocks& interlocks) {
    FakeConveyor conveyor;
    Ps4Mapper mapper;
    ConveyorControl control(conveyor, mapper);

    ASSERT_TRUE(control.update(0, 1023, live_interlocks()));
    ASSERT_EQ(conveyor.commanded_percent, 100);
    ASSERT_TRUE(control.update(0, 1023, interlocks));
    EXPECT_EQ(conveyor.commanded_percent, 0);
    EXPECT_EQ(conveyor.stop_calls, 1);
}

TEST(ConveyorControlTest, MapsTriggersWithTwelvePercentDeadzoneAndSignedRange) {
    Ps4Mapper mapper;

    EXPECT_EQ(mapper.map_conveyor_percent(0, 0), 0);
    EXPECT_EQ(mapper.map_conveyor_percent(122, 0), 0);
    EXPECT_EQ(mapper.map_conveyor_percent(123, 0), 0);
    EXPECT_EQ(mapper.map_conveyor_percent(128, 0), -1);
    EXPECT_EQ(mapper.map_conveyor_percent(0, 128), 1);
    EXPECT_EQ(mapper.map_conveyor_percent(0, 512), 43);
    EXPECT_EQ(mapper.map_conveyor_percent(0, 1023), 100);
    EXPECT_EQ(mapper.map_conveyor_percent(1023, 0), -100);
    EXPECT_EQ(mapper.map_conveyor_percent(-100, 2048), 100);
    EXPECT_EQ(mapper.map_conveyor_percent(1023, 1023), 0);
    EXPECT_EQ(mapper.map_conveyor_percent(900, 400), 0);

    FakeConveyor conveyor;
    ConveyorControl control(conveyor, mapper);
    const ConveyorInterlocks interlocks = live_interlocks();
    ASSERT_TRUE(control.update(0, 1023, interlocks));
    EXPECT_EQ(conveyor.commanded_percent, 100);
    ASSERT_TRUE(control.update(123, 1023, interlocks));
    EXPECT_EQ(conveyor.commanded_percent, 0);
    EXPECT_EQ(conveyor.stop_calls, 1);
}

TEST(ConveyorControlTest, NeutralInputStopsM3) {
    FakeConveyor conveyor;
    Ps4Mapper mapper;
    ConveyorControl control(conveyor, mapper);
    const ConveyorInterlocks interlocks = live_interlocks();

    ASSERT_TRUE(control.update(0, 900, interlocks));
    ASSERT_EQ(conveyor.commanded_percent, 86);
    ASSERT_TRUE(control.update(0, 0, interlocks));
    EXPECT_EQ(conveyor.commanded_percent, 0);
    EXPECT_EQ(conveyor.stop_calls, 1);
}

TEST(ConveyorControlTest, PropagatesConveyorWriteAndStopFailures) {
    FakeConveyor conveyor;
    Ps4Mapper mapper;
    ConveyorControl control(conveyor, mapper);
    const ConveyorInterlocks interlocks = live_interlocks();

    conveyor.set_succeeds = false;
    EXPECT_FALSE(control.update(0, 1023, interlocks));
    conveyor.set_succeeds = true;
    conveyor.stop_succeeds = false;
    EXPECT_FALSE(control.update(0, 0, interlocks));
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
    watchdog_failed.control_watchdog_ready = false;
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
    EXPECT_TRUE(conveyor_control.update(0, 1023, live_interlocks()));
    EXPECT_EQ(conveyor.commanded_percent, 100);
}

}  // namespace
