#include <gtest/gtest.h>

#include <array>
#include <cstdint>

#include "hardware_map.h"
#include "motor_command_adapter.h"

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
