#include <gtest/gtest.h>
#include <string>
#include "lidar/motor_bus.h"

TEST(LidarMotorBus, VendorM4PayloadUsesRegister16LittleEndianMaskAndSpeedScale) {
    uint8_t bytes[4]{};
    lidar::m4_bus_payload(true, bytes);
    EXPECT_EQ(bytes[0], 8); EXPECT_EQ(bytes[1], 0);
    EXPECT_EQ(bytes[2], 0xe8); EXPECT_EQ(bytes[3], 3);  // 100 * 10 = 1000.
    lidar::m4_bus_payload(false, bytes);
    EXPECT_EQ(bytes[0], 8); EXPECT_EQ(bytes[1], 0);
    EXPECT_EQ(bytes[2], 0); EXPECT_EQ(bytes[3], 0);
}
TEST(LidarMotorBus, StartCannotApplyPositivePinsUntilBusAcknowledges) {
    for (bool bus_ok : {false, true}) {
        std::string calls;
        bool pins_positive = true;
        const bool started = lidar::start_motor(
            [&]() { calls += '0'; pins_positive = false; },
            [&]() { calls += 'B'; EXPECT_FALSE(pins_positive); return bus_ok; },
            [&]() { calls += '+'; pins_positive = true; return true; });
        EXPECT_EQ(started, bus_ok);
        EXPECT_EQ(pins_positive, bus_ok);
        EXPECT_EQ(calls, bus_ok ? "0B+" : "0B");
    }
}
TEST(LidarMotorBus, StopAlwaysClearsPinsBeforeBusEvenWhenTransactionFails) {
    for (bool bus_ok : {false, true}) {
        std::string calls;
        bool pins_positive = true;
        const bool stopped = lidar::stop_motor(
            [&]() { calls += '0'; pins_positive = false; },
            [&]() { calls += 'B'; EXPECT_FALSE(pins_positive); return bus_ok; });
        EXPECT_EQ(stopped, bus_ok);
        EXPECT_FALSE(pins_positive);
        EXPECT_EQ(calls, "0B");
    }
}
