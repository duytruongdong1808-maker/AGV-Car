#include <gtest/gtest.h>

#include "calibration/wheel_test_command.h"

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
