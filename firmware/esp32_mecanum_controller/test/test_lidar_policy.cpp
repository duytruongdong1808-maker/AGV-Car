#include <gtest/gtest.h>
#include <cstddef>
#include <limits>
#include "hardware_map.h"
#include "lidar/lidar_policy.h"
#include "lidar/packet_diagnostics.h"

TEST(LidarScanWarmup, DropsFramesStartingBeforeFiveSecondsAndResetsEachRun) {
    lidar::ScanStreamWarmup gate;
    gate.reset(1000u);
    EXPECT_FALSE(gate.allow_frame(999u));
    EXPECT_FALSE(gate.allow_frame(5000999u));
    EXPECT_TRUE(gate.allow_frame(5001000u));
    EXPECT_TRUE(gate.allow_frame(5101000u));

    gate.reset(6000000u);
    EXPECT_FALSE(gate.allow_frame(10999999u));
    EXPECT_TRUE(gate.allow_frame(11000000u));
}

TEST(LidarScanWarmup, HandlesMicrosRollover) {
    lidar::ScanStreamWarmup gate;
    const uint32_t start = std::numeric_limits<uint32_t>::max() - 1000u;
    gate.reset(start);
    EXPECT_FALSE(gate.allow_frame(start - 1u));
    EXPECT_FALSE(gate.allow_frame(4998998u));
    EXPECT_TRUE(gate.allow_frame(4998999u));
}

TEST(LidarSafety, ProductionMappingUsesGroveD3D4AndExternalTb6612) {
    EXPECT_EQ(orc_profile::kM3In1Pin, 5);
    EXPECT_EQ(orc_profile::kM3In2Pin, 4);
    EXPECT_EQ(orc_profile::kI2cSdaPin, 11);
    EXPECT_EQ(orc_profile::kI2cSclPin, 12);
    EXPECT_EQ(orc_profile::kLidarRxPin, 9);
    EXPECT_EQ(orc_profile::kLidarBaud, 115200u);
    EXPECT_STREQ(orc_profile::kLidarMotorPort, "D5");
    EXPECT_EQ(orc_profile::kLidarPwmPin, 8);
    EXPECT_EQ(orc_profile::kLidarDirPin, -1);
    const int local_pins[] = {orc_profile::kM3In1Pin, orc_profile::kM3In2Pin,
                              orc_profile::kLidarPwmPin};
    for (size_t i = 0; i < sizeof(local_pins) / sizeof(local_pins[0]); ++i) {
        EXPECT_NE(local_pins[i], orc_profile::kI2cSdaPin);
        EXPECT_NE(local_pins[i], orc_profile::kI2cSclPin);
        EXPECT_NE(local_pins[i], orc_profile::kLidarRxPin);
        for (size_t j = i + 1; j < sizeof(local_pins) / sizeof(local_pins[0]); ++j)
            EXPECT_NE(local_pins[i], local_pins[j]);
    }
    EXPECT_EQ(orc_profile::kMeasuredLidarMaxDuty, 0);
    EXPECT_TRUE(orc_profile::kLidarMotorBenchOverride);
    EXPECT_FALSE(orc_profile::kLidarFixedFullDuty);
    EXPECT_FALSE(lidar::power_validated(orc_profile::kMeasuredLidarMaxDuty));
    EXPECT_FLOAT_EQ(lidar::effective_max_duty(orc_profile::kMeasuredLidarMaxDuty,
                                            orc_profile::kLidarMotorBenchOverride), 1.0f);
    lidar::Policy policy(orc_profile::kMeasuredLidarMaxDuty);
    EXPECT_FALSE(policy.start(1, true, false));
    EXPECT_STREQ(policy.reason(), "motor_power_unverified");
    EXPECT_EQ(lidar::limited_duty(1, orc_profile::kMeasuredLidarMaxDuty), 0);
    EXPECT_EQ(lidar::commanded_duty(0, 0, true, orc_profile::kLidarFixedFullDuty, false), 0);
    EXPECT_EQ(lidar::commanded_duty(0, 0, true, orc_profile::kLidarFixedFullDuty, true), 0.0f);
    EXPECT_EQ(lidar::raw_duty(lidar::commanded_duty(
        0, 0, true, orc_profile::kLidarFixedFullDuty, true), 1.0f), 0u);
}
TEST(LidarSafety, BenchOverrideMustBeExplicitAndDoesNotValidatePower) {
    EXPECT_EQ(lidar::effective_max_duty(0, false), 0);
    EXPECT_FLOAT_EQ(lidar::effective_max_duty(0, true), 1.0f);
    EXPECT_EQ(lidar::effective_max_duty(-1, true), 0);
    EXPECT_EQ(lidar::effective_max_duty(0.9f, true), 0);
    EXPECT_EQ(lidar::effective_max_duty(std::numeric_limits<float>::quiet_NaN(), true), 0);
    EXPECT_FLOAT_EQ(lidar::limited_duty(2, lidar::effective_max_duty(0, true)), 1.0f);
    EXPECT_FALSE(lidar::power_validated(1));
    EXPECT_TRUE(lidar::duty_limit_valid(1));
    EXPECT_FLOAT_EQ(lidar::effective_max_duty(0.2f, true), 0.2f);
    EXPECT_FALSE(lidar::bench_override(0.2f, true));
}
TEST(LidarSafety, InvalidLimitsAndRequestsNeverReachMotor) {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    for (float limit : {0.0f, -0.5f, 1.01f, nan}) {
        lidar::Policy policy(limit);
        EXPECT_FALSE(policy.start(0, true, false));
        EXPECT_EQ(lidar::limited_duty(0.5f, limit), 0);
    }
    EXPECT_FLOAT_EQ(lidar::limited_duty(1, 0.3f), 0.3f);
    EXPECT_EQ(lidar::limited_duty(nan, 0.3f), 0);
    EXPECT_EQ(lidar::limited_duty(-1, 0.3f), 0);
}
TEST(LidarSafety, FixedFullIgnoresPidChangesButStopStillWritesZero) {
    const float maximum = lidar::effective_max_duty(0, true);
    lidar::Policy policy(maximum);
    EXPECT_FALSE(policy.active());
    ASSERT_TRUE(policy.start(0, true, false));
    for (float pid : {0.0f, 0.2f, 0.5f, 1.0f, 2.0f}) {
        EXPECT_FLOAT_EQ(lidar::running_duty(pid, 0, true, true), 1.0f);
        EXPECT_EQ(lidar::raw_duty(lidar::running_duty(pid, 0, true, true), maximum), 2048u);
    }
    EXPECT_EQ(lidar::running_duty(-1, 0, true, true), 0);
    EXPECT_EQ(lidar::running_duty(std::numeric_limits<float>::quiet_NaN(), 0, true, true), 0);
    EXPECT_EQ(lidar::commanded_duty(0.5f, 0, true, true, false), 0);
    EXPECT_FLOAT_EQ(lidar::commanded_duty(0.5f, 0, true, true, true), 1.0f);
    EXPECT_EQ(lidar::raw_duty(2, maximum), 2048u);
    EXPECT_EQ(lidar::raw_duty(0, maximum), 0u);
    EXPECT_FLOAT_EQ(lidar::running_duty(0.1f, 0.2f, true), 0.1f);
    EXPECT_FLOAT_EQ(lidar::running_duty(0.5f, 0.2f, true), 0.2f);
    EXPECT_EQ(lidar::running_duty(0.5f, 0, false), 0);
    policy.stop("host_stop");
    policy.heartbeat(1); policy.packet(1);
    policy.check(2, true, 5, 5);
    EXPECT_FALSE(policy.active());
}
TEST(LidarSafety, PidOutputUsesBenchOverrideOnlyAsCeilingAndAllowsZero) {
    const float maximum = lidar::effective_max_duty(0, true);
    EXPECT_FLOAT_EQ(maximum, 1.0f);
    EXPECT_EQ(lidar::running_duty(0, 0, true, false), 0);
    EXPECT_FLOAT_EQ(lidar::running_duty(0.25f, 0, true, false), 0.25f);
    EXPECT_FLOAT_EQ(lidar::running_duty(0.6f, 0, true, false), 0.6f);
    EXPECT_FLOAT_EQ(lidar::running_duty(0.75f, 0, true, false), 0.75f);
    EXPECT_FLOAT_EQ(lidar::running_duty(2.0f, 0, true, false), 1.0f);
    EXPECT_EQ(lidar::raw_duty(lidar::running_duty(0, 0, true, false), maximum), 0u);
    EXPECT_EQ(lidar::raw_duty(lidar::running_duty(0.25f, 0, true, false), maximum), 512u);
    EXPECT_EQ(lidar::raw_duty(lidar::running_duty(-1, 0, true, false), maximum), 0u);
    EXPECT_EQ(lidar::commanded_duty(0.5f, 0, true, false, false), 0);
    EXPECT_FLOAT_EQ(lidar::commanded_duty(0.5f, 0, true, false, true), 0.5f);
}
TEST(LidarSafety, FixedRunningDutyStartsAtCeilingThenHoldsAfterRotation) {
    EXPECT_FLOAT_EQ(orc_profile::kLidarFixedRunningDuty, 0.0f);
    EXPECT_FLOAT_EQ(orc_profile::kLidarSpeedDutyCeiling, 0.8f);
    EXPECT_FLOAT_EQ(orc_profile::kLidarStartupDuty, 0.5f);
    EXPECT_EQ(orc_profile::kLidarStartupRampMs, 1000u);
    const float maximum = lidar::effective_max_duty(0, true);
    lidar::Policy policy(maximum);
    ASSERT_TRUE(policy.start(0, true, false));
    EXPECT_FALSE(policy.rotating());
    // Before the first speed packet the PID startup ceiling passes through.
    EXPECT_FLOAT_EQ(lidar::settled_duty(1.0f, policy.rotating(), 0.8f), 1.0f);
    policy.packet(10, 0.0f);
    EXPECT_FALSE(policy.rotating());
    policy.packet(10, 5.0f);
    EXPECT_TRUE(policy.rotating());
    for (float pid : {0.0f, 0.3f, 1.0f})
        EXPECT_FLOAT_EQ(lidar::settled_duty(pid, policy.rotating(), 0.8f), 0.8f);
    EXPECT_EQ(lidar::raw_duty(lidar::commanded_duty(
        lidar::settled_duty(1.0f, true, 0.8f), 0, true, false, true), maximum), 1638u);
    // Zero or invalid keeps the PID request.
    for (float fixed : {0.0f, -0.1f, 1.5f, std::numeric_limits<float>::quiet_NaN()})
        EXPECT_FLOAT_EQ(lidar::settled_duty(0.6f, true, fixed), 0.6f);
    policy.stop("host_stop");
    EXPECT_FALSE(policy.rotating());
    EXPECT_EQ(lidar::commanded_duty(lidar::settled_duty(1.0f, policy.rotating(), 0.8f),
                                    0, true, false, policy.active()), 0);
    ASSERT_TRUE(policy.start(20, true, false));
    EXPECT_FALSE(policy.rotating());
}
TEST(LidarSafety, FullDutyFeedbackRequiresHighPwmInsteadOfEdges) {
    EXPECT_TRUE(lidar::feedback_healthy(2048, 0, true));
    EXPECT_FALSE(lidar::feedback_healthy(2048, 0, false));
    EXPECT_FALSE(lidar::feedback_healthy(2049, 10000, true));
    EXPECT_TRUE(lidar::feedback_healthy(614, 10000, false));
    EXPECT_TRUE(lidar::feedback_healthy(614, 10000, true));
    EXPECT_FALSE(lidar::feedback_healthy(614, 0, true));
    EXPECT_FALSE(lidar::feedback_healthy(614, std::numeric_limits<float>::quiet_NaN(), false));
    EXPECT_TRUE(lidar::feedback_healthy(0, 0, false));
}
TEST(LidarSafety, PartialPwmFeedbackWaitsForCleanWindowButHasBoundedGrace) {
    EXPECT_TRUE(lidar::feedback_window_pending(512, false, 0));
    EXPECT_TRUE(lidar::feedback_window_pending(512, false, 499));
    EXPECT_FALSE(lidar::feedback_window_pending(512, false, 500));
    EXPECT_FALSE(lidar::feedback_window_pending(512, true, 0));
    EXPECT_FALSE(lidar::feedback_window_pending(0, false, 0));
    EXPECT_FALSE(lidar::feedback_window_pending(2048, false, 0));
    EXPECT_FALSE(lidar::feedback_healthy(512, 0, false, false));
    EXPECT_TRUE(lidar::feedback_healthy(512, 10000, false, true));
    EXPECT_TRUE(lidar::feedback_healthy(2048, 0, true, false));
    EXPECT_FALSE(lidar::feedback_electrical_healthy(2049, true));
    uint32_t accumulated = lidar::accumulate_unverified_partial_ms(0, 200);
    accumulated = lidar::accumulate_unverified_partial_ms(accumulated, 200);
    accumulated = lidar::accumulate_unverified_partial_ms(accumulated, 99);
    EXPECT_TRUE(lidar::feedback_window_pending(512, false, accumulated));
    accumulated = lidar::accumulate_unverified_partial_ms(accumulated, 1);
    EXPECT_EQ(accumulated, lidar::kPartialFeedbackGraceMs);
    EXPECT_FALSE(lidar::feedback_window_pending(512, false, accumulated));
    EXPECT_EQ(lidar::accumulate_unverified_partial_ms(400, 500),
              lidar::kPartialFeedbackGraceMs);
}
TEST(LidarSafety, SeparateTimersAndChannelsPreserveM3) {
    EXPECT_NE(lidar::kM3Timer, lidar::kLidarPwmTimer);
    for (auto a : lidar::kM3Channels)
        EXPECT_NE(a, lidar::kLidarPwmChannel);
    EXPECT_EQ(lidar::kM3Frequency, 1000u);
    EXPECT_EQ(lidar::kLidarPwmFrequency, 10000u);
}
TEST(LidarSafety, DiagnosticAndHardwareFaultsCannotStart) {
    lidar::Policy policy(lidar::effective_max_duty(0, true));
    EXPECT_FALSE(policy.start(0, true, true));
    EXPECT_FALSE(policy.start(0, false, false));
    EXPECT_TRUE(policy.start(0, true, false));
    policy.check(1, false, 5, 5);
    EXPECT_FALSE(policy.active());
}
TEST(LidarSafety, HostTimeoutStopsDespiteValidPacketsAndDoesNotRestart) {
    lidar::Policy policy(lidar::effective_max_duty(0, true));
    ASSERT_TRUE(policy.start(0, true, false));
    policy.packet(3999);
    policy.check(4000, true, 5, 5);
    EXPECT_FALSE(policy.active());
    EXPECT_STREQ(policy.reason(), "host_heartbeat_timeout");
    policy.heartbeat(4001); policy.packet(4001);
    EXPECT_FALSE(policy.active());
}
TEST(LidarSafety, PacketAndStartupWatchdogsAndSpeedLimit) {
    lidar::Policy policy(lidar::effective_max_duty(0, true));
    ASSERT_TRUE(policy.start(0, true, false));
    policy.heartbeat(6999); policy.check(7000, true, 0, 5);
    EXPECT_STREQ(policy.reason(), "startup_timeout");
    ASSERT_TRUE(policy.start(8000, true, false));
    policy.packet(8100); policy.check(9600, true, 5, 5);
    EXPECT_STREQ(policy.reason(), "packet_timeout");
    ASSERT_TRUE(policy.start(10000, true, false));
    policy.packet(19999); policy.heartbeat(19999); policy.check(20000, true, 3, 5);
    EXPECT_STREQ(policy.reason(), "target_speed_not_reached");
}

TEST(LidarSafety, ZeroAndNonfiniteSpeedDoNotRefreshPacketOrStartupWatchdogs) {
    lidar::Policy startup(lidar::effective_max_duty(0, true));
    ASSERT_TRUE(startup.start(0, true, false));
    startup.packet(1000, 0.0f);
    startup.packet(6000, -1.0f);
    startup.packet(6500, std::numeric_limits<float>::quiet_NaN());
    startup.heartbeat(3000);
    startup.heartbeat(6000);
    startup.check(7000, true, 0.0f, 5.0f);
    EXPECT_FALSE(startup.active());
    EXPECT_STREQ(startup.reason(), "startup_timeout");

    lidar::Policy feedback(lidar::effective_max_duty(0, true));
    ASSERT_TRUE(feedback.start(0, true, false));
    feedback.packet(10, 5.0f);
    feedback.packet(500, 0.0f);
    feedback.packet(800, std::numeric_limits<float>::infinity());
    feedback.check(1509, true, 5.0f, 5.0f);
    EXPECT_TRUE(feedback.active());
    feedback.check(1510, true, 5.0f, 5.0f);
    EXPECT_FALSE(feedback.active());
    EXPECT_STREQ(feedback.reason(), "packet_timeout");
}

TEST(LidarSafety, ForwardZeroSpeedPacketsAfterFeedbackDoNotRefreshWatchdog) {
    lidar::Policy policy(lidar::effective_max_duty(0, true));
    lidar::PacketDiagnostics diagnostics;
    uint8_t packet[22]{};
    packet[0] = 0xfa;
    packet[1] = 0xa0;
    packet[3] = 0x4b; // 5 Hz positive-speed baseline.
    ASSERT_TRUE(policy.start(0, true, false));
    ASSERT_TRUE(diagnostics.observe_checksum_valid(packet, sizeof(packet)));
    policy.packet(10, 5.0f);

    for (uint8_t offset = 1; offset <= 10; ++offset) {
        packet[1] = static_cast<uint8_t>(0xa0 + offset);
        packet[2] = packet[3] = 0;
        EXPECT_FALSE(diagnostics.observe_checksum_valid(packet, sizeof(packet)));
    }
    EXPECT_EQ(diagnostics.zero_speed_packets, 10u);
    EXPECT_EQ(diagnostics.index_transitions, 0u);

    policy.check(1509, true, 5.0f, 5.0f);
    EXPECT_TRUE(policy.active());
    policy.check(1510, true, 5.0f, 5.0f);
    EXPECT_FALSE(policy.active());
    EXPECT_STREQ(policy.reason(), "packet_timeout");
}

TEST(LidarSafety, WatchdogsSurviveClockWrap) {
    lidar::Policy policy(0.3f);
    constexpr uint32_t start = 0xfffffff0u;
    ASSERT_TRUE(policy.start(start, true, false));
    policy.packet(start + 1);
    policy.heartbeat(start + 1499);
    policy.check(start + 1501, true, 5, 5);
    EXPECT_STREQ(policy.reason(), "packet_timeout");
}

TEST(LidarSafety, ConsoleTargetRangeMatchesRecommendation) {
    EXPECT_FLOAT_EQ(bench::kMinTargetHz, 5.0f);
    EXPECT_FLOAT_EQ(bench::kMaxTargetHz, 6.0f);
    bench::Command command;
    EXPECT_TRUE(bench::parseCommand("target 5", command));
    EXPECT_FLOAT_EQ(command.target_hz, 5.0f);
    EXPECT_TRUE(bench::parseCommand("target 5.5", command));
    EXPECT_FLOAT_EQ(command.target_hz, 5.5f);
    EXPECT_TRUE(bench::parseCommand("target 6", command));
    EXPECT_FLOAT_EQ(command.target_hz, 6.0f);
    for (const char* input : {"target 4.99", "target 6.01", "target 7",
                              "target inf", "target nan"})
        EXPECT_FALSE(bench::parseCommand(input, command));
}

TEST(LidarSafety, OverspeedNeedsFreshDwellAndResetsOnRecoveryOrRestart) {
    lidar::Policy policy(0.3f);
    ASSERT_TRUE(policy.start(0, true, false));

    policy.packet(10, 6.6f); // One outlier must not stop the run.
    for (uint32_t now = 11; now < 311; now += 2)
        policy.check(now, true, 6.6f, 5.0f); // Stale status checks add no samples.
    EXPECT_TRUE(policy.active());

    policy.packet(320, 6.6f);
    EXPECT_TRUE(policy.active()); // Two fresh high readings are insufficient.
    policy.packet(600, 6.5f); // The threshold itself is allowed and clears the dwell.
    policy.packet(601, 6.6f);
    policy.packet(700, 6.6f);
    policy.packet(900, 6.6f);
    EXPECT_TRUE(policy.active()); // Three readings, but less than 300 ms after recovery.
    policy.packet(901, 6.6f);
    EXPECT_FALSE(policy.active());
    EXPECT_STREQ(policy.reason(), "overspeed");

    ASSERT_TRUE(policy.start(2000, true, false)); // Explicit restart clears the stop.
    EXPECT_STREQ(policy.reason(), "none");
    policy.packet(2001, 6.6f);
    policy.packet(2401, 6.6f);
    EXPECT_TRUE(policy.active()); // A new run still needs a third fresh reading.
    policy.packet(2402, 6.6f);
    EXPECT_FALSE(policy.active());
    EXPECT_STREQ(policy.reason(), "overspeed");

    ASSERT_TRUE(policy.start(3000, true, false));
    policy.packet(3001, 6.6f);
    policy.check(3301, true, 6.6f, 5.0f);
    EXPECT_TRUE(policy.active()); // Repeated stale speed cannot satisfy the dwell.
    policy.check(4501, true, 6.6f, 5.0f);
    EXPECT_FALSE(policy.active());
    EXPECT_STREQ(policy.reason(), "packet_timeout");

    ASSERT_TRUE(policy.start(5000, true, false));
    policy.packet(5010, 6.6f);
    policy.packet(5100, 5.0f);
    policy.packet(5200, 6.6f);
    policy.packet(5300, 6.6f);
    policy.packet(5500, 6.6f);
    EXPECT_FALSE(policy.active());
    EXPECT_STREQ(policy.reason(), "overspeed");

    ASSERT_TRUE(policy.start(6000, true, false));
    policy.packet(6001, 6.6f);
    policy.stop("host_stop");
    ASSERT_TRUE(policy.start(6100, true, false));
    policy.packet(6101, 6.6f);
    policy.packet(6401, 6.6f);
    EXPECT_TRUE(policy.active());
}

TEST(LidarSafety, FormerFivePointSixHzOutlierIsBelowOverspeedGuard) {
    lidar::Policy policy(0.3f);
    ASSERT_TRUE(policy.start(0, true, false));
    policy.packet(1, 5.6f);
    policy.packet(200, 5.6f);
    policy.packet(400, 5.6f);
    EXPECT_TRUE(policy.active());
}

TEST(LidarSafety, DuplicateOnlyStreamDoesNotRefreshPacketWatchdog) {
    lidar::Policy policy(0.3f);
    lidar::PacketDiagnostics diagnostics;
    uint8_t packet[22]{};
    packet[0] = 0xfa;
    packet[1] = 0xa0;
    packet[2] = 0x00;
    packet[3] = 0x4b; // 5 Hz positive-speed measurement.
    ASSERT_TRUE(policy.start(0, true, false));

    ASSERT_TRUE(diagnostics.observe_checksum_valid(packet, sizeof(packet)));
    policy.packet(10, 5.0f);
    for (uint32_t now = 20; now <= 1500; now += 20) {
        EXPECT_FALSE(diagnostics.observe_checksum_valid(packet, sizeof(packet)));
        policy.check(now, true, 5.0f, 5.0f);
    }
    EXPECT_TRUE(policy.active());

    policy.check(1510, true, 5.0f, 5.0f);
    EXPECT_FALSE(policy.active());
    EXPECT_STREQ(policy.reason(), "packet_timeout");
    EXPECT_EQ(diagnostics.duplicate_indices, 75u);
    diagnostics.reset_sequence();
    EXPECT_TRUE(diagnostics.observe_checksum_valid(packet, sizeof(packet)));
    EXPECT_EQ(diagnostics.duplicate_indices, 75u); // Run baseline resets, diagnostics do not.
}
TEST(LidarSafety, WifiRunSurvivesNineSecondsWithoutPing) {
    lidar::Policy policy(lidar::effective_max_duty(0, true));
    ASSERT_TRUE(policy.start(0, true, false, lidar::kWifiHeartbeatTimeoutMs,
                             "wifi_heartbeat_timeout"));
    policy.packet(9999);
    policy.check(9999, true, 5, 5);
    EXPECT_TRUE(policy.active());
}
TEST(LidarSafety, WifiRunStopsAtTenSecondsWithWifiReason) {
    lidar::Policy policy(lidar::effective_max_duty(0, true));
    ASSERT_TRUE(policy.start(0, true, false, lidar::kWifiHeartbeatTimeoutMs,
                             "wifi_heartbeat_timeout"));
    policy.packet(9999);
    policy.check(10000, true, 5, 5);
    EXPECT_FALSE(policy.active());
    EXPECT_STREQ(policy.reason(), "wifi_heartbeat_timeout");
}
TEST(LidarSafety, RestartAfterWifiRunUsesDefaultHostTimeout) {
    lidar::Policy policy(lidar::effective_max_duty(0, true));
    ASSERT_TRUE(policy.start(0, true, false, lidar::kWifiHeartbeatTimeoutMs,
                             "wifi_heartbeat_timeout"));
    policy.stop("host_stop");
    ASSERT_TRUE(policy.start(20000, true, false));
    policy.packet(23999);
    policy.check(24000, true, 5, 5);
    EXPECT_FALSE(policy.active());
    EXPECT_STREQ(policy.reason(), "host_heartbeat_timeout");
}
