#include <gtest/gtest.h>

#include "calibration/wheel_test_command.h"

namespace {

class FakeWheelDriver {
public:
    void stop(uint8_t ports) {
        stopped_ports = ports;
        communication_ok = stop_succeeds;
    }
    bool communicationOk() const { return communication_ok; }

    bool stop_succeeds = true;
    bool communication_ok = true;
    uint8_t stopped_ports = 0;
};

}  // namespace

TEST(WheelTestCommand, ParsesPulse) {
    wheel_test::Pulse pulse{};

    ASSERT_TRUE(wheel_test::parse_pulse_command("PULSE 1 15 1000", pulse));
    EXPECT_EQ(pulse.wheel_index, 0);
    EXPECT_EQ(pulse.duty_percent, 15);
    EXPECT_EQ(pulse.duration_ms, 1000u);

    ASSERT_TRUE(wheel_test::parse_pulse_command("PULSE 4 100 10000", pulse));
    EXPECT_EQ(pulse.wheel_index, 3);
    EXPECT_EQ(pulse.duty_percent, 100);
    EXPECT_EQ(pulse.duration_ms, 10000u);
}

TEST(WheelTestCommand, ParsesLegacyPortShortcut) {
    wheel_test::Pulse pulse{};
    ASSERT_TRUE(wheel_test::parse_wheel_test_command("3", pulse));
    EXPECT_EQ(pulse.wheel_index, 2);
    EXPECT_EQ(pulse.duty_percent, 15);
    EXPECT_EQ(pulse.duration_ms, 750u);
}

TEST(WheelTestCommand, StopAndConfirmReturnsDriverStatus) {
    FakeWheelDriver driver;
    driver.stop_succeeds = false;
    EXPECT_FALSE(wheel_test::stop_and_confirm(driver, 0x33));
    EXPECT_EQ(driver.stopped_ports, 0x33);

    driver.stop_succeeds = true;
    EXPECT_TRUE(wheel_test::stop_and_confirm(driver, 0x33));
}

TEST(WheelTestCommand, RejectsInvalidWheel) {
    wheel_test::Pulse pulse{};
    EXPECT_FALSE(wheel_test::parse_pulse_command("PULSE 0 15 1000", pulse));
    EXPECT_FALSE(wheel_test::parse_pulse_command("PULSE 5 15 1000", pulse));
}

TEST(WheelTestCommand, RejectsInvalidDuty) {
    wheel_test::Pulse pulse{};
    EXPECT_FALSE(wheel_test::parse_pulse_command("PULSE 1 0 1000", pulse));
    EXPECT_FALSE(wheel_test::parse_pulse_command("PULSE 1 101 1000", pulse));
}

TEST(WheelTestCommand, RejectsInvalidDuration) {
    wheel_test::Pulse pulse{};
    EXPECT_FALSE(wheel_test::parse_pulse_command("PULSE 1 15 99", pulse));
    EXPECT_FALSE(wheel_test::parse_pulse_command("PULSE 1 15 10001", pulse));
}

TEST(WheelTestCommand, RejectsMalformedOrTrailingTokens) {
    wheel_test::Pulse pulse{};
    EXPECT_FALSE(wheel_test::parse_pulse_command("PULSE1 15 1000", pulse));
    EXPECT_FALSE(wheel_test::parse_pulse_command("PULSE 1 15", pulse));
    EXPECT_FALSE(wheel_test::parse_pulse_command("PULSE 1 15 1000 extra", pulse));
    EXPECT_FALSE(wheel_test::parse_pulse_command("PULSE 1 15 abc", pulse));
}
