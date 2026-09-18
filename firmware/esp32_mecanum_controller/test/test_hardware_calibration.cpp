#include <gtest/gtest.h>

#include "hardware_map.h"

TEST(HardwareCalibrationTest, InitialDriveMeasurementsUnlockTeleopButKeepOdometryLocked) {
    EXPECT_TRUE(orc_robot_config::robot_config_is_valid());
    EXPECT_TRUE(orc_profile::measurements_are_valid());
    EXPECT_TRUE(orc_profile::hardware_map_is_valid());
    EXPECT_FALSE(orc_profile::odometry_measurements_are_valid());
}
TEST(HardwareCalibrationTest, LogicalWheelMappingKeepsOnlyRearEncoders) {
    EXPECT_EQ(orc_profile::kWheelPorts[0], 0x01);  // M1 front-left
    EXPECT_EQ(orc_profile::kWheelPorts[1], 0x02);  // M2 front-right
    EXPECT_EQ(orc_profile::kWheelPorts[2], 0x10);  // E1 rear-left
    EXPECT_EQ(orc_profile::kWheelPorts[3], 0x20);  // E2 rear-right
}
