#include <gtest/gtest.h>

#include "hardware_map.h"

TEST(HardwareCalibrationTest, UnmeasuredGeometryKeepsNormalDriveLocked) {
    EXPECT_FALSE(orc_robot_config::robot_config_is_valid());
    EXPECT_FALSE(orc_profile::measurements_are_valid());
    EXPECT_FALSE(orc_profile::hardware_map_is_valid());
    EXPECT_FALSE(orc_profile::odometry_measurements_are_valid());

    // Keep the firmware-specific measured values intact while generated
    // geometry remains at its safety sentinel.
    EXPECT_EQ(orc_profile::kMeasuredE1EncoderPolarity, -1);
    EXPECT_EQ(orc_profile::kMeasuredE2EncoderPolarity, 1);
    EXPECT_EQ(orc_profile::kMeasuredGyroZPolarity, -1);
    EXPECT_TRUE(orc_profile::kMeasuredGyroZBiasValid);
}

TEST(HardwareCalibrationTest, LogicalWheelMappingRemainsAvailableWhenDriveLocked) {
    EXPECT_FALSE(orc_profile::hardware_map_is_valid());
    EXPECT_EQ(orc_profile::kWheelPorts[0], 0x01);  // M1 front-left
    EXPECT_EQ(orc_profile::kWheelPorts[1], 0x02);  // M2 front-right
    EXPECT_EQ(orc_profile::kWheelPorts[2], 0x10);  // E1 rear-left
    EXPECT_EQ(orc_profile::kWheelPorts[3], 0x20);  // E2 rear-right
}

TEST(HardwareCalibrationTest, ConveyorUsesIndependentM3PortAndForwardPolarity) {
    EXPECT_EQ(orc_profile::kConveyorPort, 0x04);
    EXPECT_EQ(orc_profile::kConveyorDirection, 1);
}
