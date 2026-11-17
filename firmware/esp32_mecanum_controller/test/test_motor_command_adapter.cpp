#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <limits>

#include "control_loop/control_loop.h"
#include "hardware_map.h"
#include "mecanum/mecanum.h"
#include "drivers/motor_command_adapter.h"

namespace {

class FakeMotorDriver {
public:
    void setMotors(uint8_t port, int percent) {
        ++set_call_count;
        if (set_call_count == fail_on_set_call) {
            io_ok = false;
            return;
        }
        last_port = port;
        last_percent = percent;
        io_ok = true;
    }

    void stop(uint8_t ports) {
        ++stop_call_count;
        last_stop_mask = ports;
        io_ok = !fail_stop;
    }

    bool communicationOk() const { return io_ok; }

    int fail_on_set_call = -1;
    bool fail_stop = false;
    int set_call_count = 0;
    int stop_call_count = 0;
    uint8_t last_port = 0;
    uint8_t last_stop_mask = 0;
    int last_percent = 0;
    bool io_ok = true;
};

}  // namespace

TEST(MotorCommandAdapterTest, ChecksEachWheelWriteAndLatchesTheFirstFailure) {
    for (int failing_call = 1; failing_call <= 4; ++failing_call) {
        FakeMotorDriver driver;
        driver.fail_on_set_call = failing_call;
        MotorCommandAdapter<FakeMotorDriver> adapter(driver);

        for (int wheel = 0; wheel < failing_call - 1; ++wheel) {
            ASSERT_TRUE(adapter.set_velocity(wheel, 0.25f));
        }
        EXPECT_FALSE(adapter.set_velocity(failing_call - 1, 0.25f));
        EXPECT_TRUE(adapter.io_faulted());
        EXPECT_EQ(driver.set_call_count, failing_call);
        EXPECT_FALSE(adapter.set_velocity(failing_call, 0.5f));
        EXPECT_EQ(driver.set_call_count, failing_call);

        EXPECT_TRUE(adapter.stop_all());
        EXPECT_EQ(driver.stop_call_count, 1);
        EXPECT_EQ(adapter.get_commanded_duty(0), 0.0f);
        EXPECT_EQ(adapter.get_commanded_duty(1), 0.0f);
        EXPECT_EQ(adapter.get_commanded_duty(2), 0.0f);
        EXPECT_EQ(adapter.get_commanded_duty(3), 0.0f);
        EXPECT_TRUE(adapter.io_faulted());

        driver.fail_on_set_call = -1;
        adapter.clear_io_fault();
        EXPECT_TRUE(adapter.set_velocity(0, 0.5f));
    }
}

TEST(MotorCommandAdapterTest, MapsEachWheelAndDirectionToItsDriverPort) {
    FakeMotorDriver driver;
    MotorCommandAdapter<FakeMotorDriver> adapter(driver);

    for (int wheel = 0; wheel < 4; ++wheel) {
        ASSERT_TRUE(adapter.set_velocity(wheel, 0.5f));
        EXPECT_EQ(driver.last_port, orc_profile::kWheelPorts[wheel]);
        EXPECT_EQ(driver.last_percent,
                  static_cast<int>(50 * orc_profile::kWheelDirection[wheel]));
    }
}

TEST(MotorCommandAdapterTest, WheelStopDoesNotStopTheIndependentConveyor) {
    FakeMotorDriver driver;
    MotorCommandAdapter<FakeMotorDriver> adapter(driver);

    ASSERT_TRUE(adapter.set_percent(35));
    ASSERT_TRUE(adapter.stop_all());
    EXPECT_EQ(driver.last_stop_mask,
              orc_profile::kWheelPorts[0] | orc_profile::kWheelPorts[1] |
                  orc_profile::kWheelPorts[2] | orc_profile::kWheelPorts[3]);
    EXPECT_EQ(adapter.get_commanded_percent(), 35);

    ASSERT_TRUE(adapter.stop());
    EXPECT_EQ(driver.last_stop_mask, orc_profile::kConveyorPort);
    EXPECT_EQ(adapter.get_commanded_percent(), 0);
}

TEST(MotorCommandAdapterTest, MapsAndClampsConveyorSpeedOnM3) {
    FakeMotorDriver driver;
    MotorCommandAdapter<FakeMotorDriver> adapter(driver);

    ASSERT_TRUE(adapter.set_percent(42));
    EXPECT_EQ(driver.last_port, orc_profile::kConveyorPort);
    EXPECT_EQ(driver.last_percent,
              42 * orc_profile::kConveyorDirection);
    EXPECT_EQ(adapter.get_commanded_percent(), 42);

    ASSERT_TRUE(adapter.set_percent(-140));
    EXPECT_EQ(driver.last_port, orc_profile::kConveyorPort);
    EXPECT_EQ(driver.last_percent,
              -100 * orc_profile::kConveyorDirection);
    EXPECT_EQ(adapter.get_commanded_percent(), -100);
}

TEST(MotorCommandAdapterTest, FailedConveyorWriteLatchesMotorIoFault) {
    FakeMotorDriver driver;
    MotorCommandAdapter<FakeMotorDriver> adapter(driver);
    driver.fail_on_set_call = 1;

    EXPECT_FALSE(adapter.set_percent(25));
    EXPECT_TRUE(adapter.io_faulted());
    EXPECT_FALSE(adapter.set_percent(50));
    EXPECT_EQ(driver.set_call_count, 1);

    driver.fail_on_set_call = -1;
    EXPECT_TRUE(adapter.stop());
    EXPECT_EQ(driver.last_stop_mask, orc_profile::kConveyorPort);
    EXPECT_TRUE(adapter.io_faulted());
}

TEST(MotorCommandAdapterTest, FailedStopLatchesFaultButRecoveredBusCanStop) {
    FakeMotorDriver driver;
    driver.fail_stop = true;
    MotorCommandAdapter<FakeMotorDriver> adapter(driver);

    EXPECT_FALSE(adapter.stop_all());
    EXPECT_TRUE(adapter.io_faulted());
    EXPECT_EQ(driver.stop_call_count, 1);

    driver.fail_stop = false;
    EXPECT_TRUE(adapter.stop_all());
    EXPECT_EQ(driver.stop_call_count, 2);
    EXPECT_TRUE(adapter.io_faulted());

    adapter.clear_io_fault();
    EXPECT_TRUE(adapter.stop_all());
    EXPECT_EQ(driver.stop_call_count, 3);
}

TEST(MotorCommandAdapterTest, RejectsNonFiniteDutyBeforeDriverWriteOrFaultLatch) {
    const float invalid_duties[] = {
        std::numeric_limits<float>::quiet_NaN(),
        std::numeric_limits<float>::infinity(),
        -std::numeric_limits<float>::infinity(),
    };

    for (float duty : invalid_duties) {
        FakeMotorDriver driver;
        MotorCommandAdapter<FakeMotorDriver> adapter(driver);
        ASSERT_TRUE(adapter.set_velocity(0, 0.25f));

        EXPECT_FALSE(adapter.set_velocity(0, duty));
        EXPECT_EQ(driver.set_call_count, 1);
        EXPECT_EQ(driver.last_percent, 25);
        EXPECT_FLOAT_EQ(adapter.get_commanded_duty(0), 0.25f);
        EXPECT_FALSE(adapter.io_faulted());
    }
}

TEST(MotorCommandAdapterTest,
     ControlLoopStopsOnNonFiniteTwistAndRecoversOnNewValidCommand) {
    FakeMotorDriver driver;
    MotorCommandAdapter<FakeMotorDriver> motors(driver);
    MecanumKinematics kinematics(0.22f, 0.23f);
    ControlLoop loop(motors, kinematics, 1.0f, /*hardware_measured=*/true);
    loop.set_agent_connected(true);

    loop.on_command({0.30f, 0.0f, 0.0f}, 1000);
    ASSERT_EQ(loop.update(1000), StopReason::kNone);
    ASSERT_EQ(driver.set_call_count, 4);

    const float invalid_values[] = {
        std::numeric_limits<float>::quiet_NaN(),
        std::numeric_limits<float>::infinity(),
        -std::numeric_limits<float>::infinity(),
    };
    int stop_count = 0;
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
            EXPECT_EQ(driver.set_call_count, 4);
            EXPECT_EQ(driver.stop_call_count, ++stop_count);
            EXPECT_FALSE(motors.io_faulted());
            for (int wheel = 0; wheel < 4; ++wheel) {
                EXPECT_FLOAT_EQ(motors.get_commanded_duty(wheel), 0.0f);
            }
            ++now_us;
        }
    }

    loop.on_command({0.30f, 0.0f, 0.0f}, now_us);
    EXPECT_EQ(loop.update(now_us), StopReason::kNone);
    EXPECT_EQ(driver.set_call_count, 8);
    EXPECT_FALSE(motors.io_faulted());
}
