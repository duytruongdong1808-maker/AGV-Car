#include <gtest/gtest.h>

#include "control_loop/battery_guard.h"

namespace {

using Level = BatteryGuard::Level;

TEST(BatteryGuard, HealthyPackStaysOk) {
    BatteryGuard guard(7.2f, 6.8f);
    EXPECT_EQ(guard.update(8.1f, 0), Level::Ok);
    EXPECT_TRUE(guard.autonomous_ok());
    EXPECT_TRUE(guard.remote_ok());
}

TEST(BatteryGuard, BriefSagUnderLoadIsIgnored) {
    BatteryGuard guard(7.2f, 6.8f);
    guard.update(6.5f, 0);
    EXPECT_EQ(guard.update(6.5f, 1999), Level::Ok);
    EXPECT_EQ(guard.update(7.6f, 2100), Level::Ok);
    EXPECT_EQ(guard.update(6.5f, 2200), Level::Ok);  // timer restarted
}

TEST(BatteryGuard, SustainedLowBlocksAutonomousOnly) {
    BatteryGuard guard(7.2f, 6.8f);
    guard.update(7.0f, 0);
    EXPECT_EQ(guard.update(7.0f, 2000), Level::Low);
    EXPECT_FALSE(guard.autonomous_ok());
    EXPECT_TRUE(guard.remote_ok());
}

TEST(BatteryGuard, SustainedCriticalBlocksRemote) {
    BatteryGuard guard(7.2f, 6.8f);
    guard.update(6.6f, 0);
    EXPECT_EQ(guard.update(6.6f, 2000), Level::Critical);
    EXPECT_FALSE(guard.remote_ok());
}

TEST(BatteryGuard, RecoveryNeedsHysteresis) {
    BatteryGuard guard(7.2f, 6.8f);
    guard.update(6.6f, 0);
    ASSERT_EQ(guard.update(6.6f, 2000), Level::Critical);
    EXPECT_EQ(guard.update(6.85f, 2100), Level::Critical);  // below 6.9
    EXPECT_EQ(guard.update(6.95f, 2200), Level::Low);       // still below 7.3
    EXPECT_EQ(guard.update(7.25f, 2300), Level::Low);
    EXPECT_EQ(guard.update(7.35f, 2400), Level::Ok);
}

TEST(BatteryGuard, UnknownReadingKeepsTheLastLevelAndResetsTimers) {
    BatteryGuard guard(7.2f, 6.8f);
    guard.update(7.0f, 0);
    guard.update(0.0f, 1500);  // driver not reporting
    EXPECT_EQ(guard.update(7.0f, 2500), Level::Ok);  // timer restarted at 2500
    EXPECT_EQ(guard.update(7.0f, 4500), Level::Low);
}

}  // namespace
