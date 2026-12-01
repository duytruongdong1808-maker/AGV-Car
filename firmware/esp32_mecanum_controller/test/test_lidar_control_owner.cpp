#include <gtest/gtest.h>

#include "control_loop/ps4_link.h"
#include "lidar/control_owner.h"

TEST(LidarPs4Control, CircleRequiresReleaseThenTogglesOncePerPress) {
    lidar::CircleToggle toggle;

    EXPECT_EQ(toggle.update(true, true, false), lidar::ToggleAction::None);
    EXPECT_EQ(toggle.update(true, true, false), lidar::ToggleAction::None);
    EXPECT_EQ(toggle.update(true, false, false), lidar::ToggleAction::None);
    EXPECT_EQ(toggle.update(true, true, false), lidar::ToggleAction::Start);
    EXPECT_EQ(toggle.update(true, true, true), lidar::ToggleAction::None);
    EXPECT_EQ(toggle.update(true, false, true), lidar::ToggleAction::None);
    EXPECT_EQ(toggle.update(true, true, true), lidar::ToggleAction::Stop);
}

TEST(LidarPs4Control, ReconnectRequiresReleaseBeforeAnotherToggle) {
    lidar::CircleToggle toggle;

    EXPECT_EQ(toggle.update(true, false, false), lidar::ToggleAction::None);
    EXPECT_EQ(toggle.update(true, true, false), lidar::ToggleAction::Start);
    EXPECT_EQ(toggle.update(false, true, true), lidar::ToggleAction::None);
    EXPECT_EQ(toggle.update(true, true, false), lidar::ToggleAction::None);
    EXPECT_EQ(toggle.update(true, false, false), lidar::ToggleAction::None);
    EXPECT_EQ(toggle.update(true, true, false), lidar::ToggleAction::Start);
}

TEST(LidarPs4Control, AutoIgnoresCircleWithoutStoppingAnExistingScan) {
    lidar::CircleToggle toggle;
    EXPECT_EQ(toggle.update(true, false, false), lidar::ToggleAction::None);
    ASSERT_EQ(toggle.update(true, true, false), lidar::ToggleAction::Start);
    EXPECT_EQ(toggle.update(true, false, true, true), lidar::ToggleAction::None);
    const auto ignored = toggle.update(true, true, true, true);
    EXPECT_EQ(ignored, lidar::ToggleAction::None);
    const auto decision = lidar::arbitrate_cycle(
        true, lidar::ControlSource::Ps4, true, ignored, false, false, nullptr, 0);
    EXPECT_EQ(decision.stop, lidar::StopRequest::None);
    EXPECT_FALSE(decision.start_from_ps4);
    // A held press ignored during Auto cannot toggle on return to Manual.
    EXPECT_EQ(toggle.update(true, true, true, false), lidar::ToggleAction::None);
    EXPECT_EQ(toggle.update(true, false, true, false), lidar::ToggleAction::None);
    EXPECT_EQ(toggle.update(true, true, true, false), lidar::ToggleAction::Stop);
}

TEST(LidarPs4Control, AutoCannotStartLidarWithCircle) {
    lidar::CircleToggle toggle;
    EXPECT_EQ(toggle.update(true, false, false), lidar::ToggleAction::None);
    EXPECT_EQ(toggle.update(true, true, false, true), lidar::ToggleAction::None);
    EXPECT_EQ(toggle.update(true, true, false, false), lidar::ToggleAction::None);
}

TEST(LidarPs4Control, OnlyTheCurrentOwnerCanRefreshItsHeartbeat) {
    EXPECT_FALSE(lidar::owns_heartbeat(lidar::ControlSource::None,
                                       lidar::ControlSource::Usb));
    EXPECT_TRUE(lidar::owns_heartbeat(lidar::ControlSource::Ps4,
                                      lidar::ControlSource::Ps4));
    EXPECT_FALSE(lidar::owns_heartbeat(lidar::ControlSource::Ps4,
                                       lidar::ControlSource::Usb));
    EXPECT_TRUE(lidar::owns_heartbeat(lidar::ControlSource::Usb,
                                      lidar::ControlSource::Usb));
    EXPECT_FALSE(lidar::owns_heartbeat(lidar::ControlSource::Usb,
                                       lidar::ControlSource::Ps4));
    EXPECT_STREQ(lidar::control_source_name(lidar::ControlSource::None), "none");
    EXPECT_STREQ(lidar::control_source_name(lidar::ControlSource::Ps4), "ps4");
    EXPECT_STREQ(lidar::control_source_name(lidar::ControlSource::Usb), "usb");
}

TEST(LidarPs4Control, ForeignUsbTrafficCannotKeepPs4LeaseAlive) {
    lidar::Policy policy(1.0f);
    ASSERT_TRUE(policy.start(0, true, false));

    EXPECT_FALSE(lidar::refresh_heartbeat_if_owned(
        policy, lidar::ControlSource::Ps4, lidar::ControlSource::Usb, 3999));
    policy.check(3999, true, 5.0f, 5.0f);
    EXPECT_TRUE(policy.active());
    policy.check(4000, true, 5.0f, 5.0f);
    EXPECT_FALSE(policy.active());
    EXPECT_STREQ(policy.reason(), "host_heartbeat_timeout");
}

TEST(LidarPs4Control, Ps4OwnerCanRefreshLeaseButCannotHandItToUsb) {
    lidar::Policy policy(1.0f);
    ASSERT_TRUE(policy.start(0, true, false));

    EXPECT_TRUE(lidar::refresh_heartbeat_if_owned(
        policy, lidar::ControlSource::Ps4, lidar::ControlSource::Ps4, 3999));
    policy.check(4000, true, 5.0f, 5.0f);
    EXPECT_TRUE(policy.active());
    EXPECT_TRUE(lidar::start_permitted(false, lidar::ControlSource::None,
                                       lidar::ControlSource::Usb));
    EXPECT_FALSE(lidar::start_permitted(true, lidar::ControlSource::Ps4,
                                        lidar::ControlSource::Usb));
    EXPECT_TRUE(lidar::start_permitted(true, lidar::ControlSource::Ps4,
                                       lidar::ControlSource::Ps4));
}

TEST(LidarPs4Control, Ps4OwnerRunsBeyondUsbTimeoutAndUsbRunIgnoresPs4Loss) {
    lidar::Policy ps4_policy(1.0f);
    ASSERT_TRUE(ps4_policy.start(0, true, false));
    for (uint32_t now = 500; now <= 4500; now += 500) {
        EXPECT_TRUE(lidar::refresh_heartbeat_if_owned(
            ps4_policy, lidar::ControlSource::Ps4,
            lidar::ControlSource::Ps4, now));
        ps4_policy.packet(now);
        ps4_policy.check(now, true, 5.0f, 5.0f);
        EXPECT_TRUE(ps4_policy.active());
    }

    const auto usb_owner_after_ps4_loss = lidar::arbitrate_cycle(
        true, lidar::ControlSource::Usb, false, lidar::ToggleAction::None,
        false, false, nullptr, 0);
    EXPECT_EQ(usb_owner_after_ps4_loss.stop, lidar::StopRequest::None);

    lidar::Policy usb_policy(1.0f);
    ASSERT_TRUE(usb_policy.start(0, true, false));
    for (uint32_t now = 500; now <= 4500; now += 500) {
        EXPECT_TRUE(lidar::refresh_heartbeat_if_owned(
            usb_policy, lidar::ControlSource::Usb,
            lidar::ControlSource::Usb, now));
        usb_policy.packet(now);
        usb_policy.check(now, true, 5.0f, 5.0f);
        EXPECT_TRUE(usb_policy.active());
    }
}

TEST(LidarPs4Control, Ps4FreshnessExpiryStopsPs4OwnedRun) {
    Ps4PacketFreshness freshness;
    freshness.mark_packet(1000);

    EXPECT_TRUE(freshness.live(126000));
    const auto within_grace = lidar::arbitrate_cycle(
        true, lidar::ControlSource::Ps4, freshness.live(126000),
        lidar::ToggleAction::None, false, false, nullptr, 0);
    EXPECT_EQ(within_grace.stop, lidar::StopRequest::None);

    EXPECT_FALSE(freshness.live(126001));
    const auto expired = lidar::arbitrate_cycle(
        true, lidar::ControlSource::Ps4, freshness.live(126001),
        lidar::ToggleAction::None, false, false, nullptr, 0);
    EXPECT_EQ(expired.stop, lidar::StopRequest::Ps4Disconnected);
}

TEST(LidarPs4Control, Ps4StartWinsSimultaneousUsbStart) {
    const bench::Command usb_start{bench::CommandType::Start, 0};
    const auto decision = lidar::arbitrate_cycle(
        false, lidar::ControlSource::None, true, lidar::ToggleAction::Start,
        false, false, &usb_start, 1);
    EXPECT_EQ(decision.stop, lidar::StopRequest::None);
    EXPECT_TRUE(decision.start_from_ps4);
    EXPECT_FALSE(lidar::start_permitted(true, lidar::ControlSource::Ps4,
                                        lidar::ControlSource::Usb));
}

TEST(LidarPs4Control, StopRequestsWinOverCircleAndQueuedStarts) {
    const bench::Command usb_start{bench::CommandType::Start, 0};

    const auto usb_stop = lidar::arbitrate_cycle(
        false, lidar::ControlSource::None, true, lidar::ToggleAction::Start,
        true, false, &usb_start, 1);
    EXPECT_EQ(usb_stop.stop, lidar::StopRequest::Usb);
    EXPECT_FALSE(usb_stop.start_from_ps4);
    EXPECT_TRUE(usb_stop.suppress_queued_commands);

    const auto circle_stop = lidar::arbitrate_cycle(
        true, lidar::ControlSource::Usb, true, lidar::ToggleAction::Stop,
        false, false, &usb_start, 1);
    EXPECT_EQ(circle_stop.stop, lidar::StopRequest::Ps4ToggleOff);
    EXPECT_TRUE(circle_stop.suppress_queued_commands);
}

TEST(LidarPs4Control, StreamOffAfterQueuedStartSuppressesTheWholeCommandBatch) {
    const bench::Command commands[] = {
        {bench::CommandType::Start, 0},
        {bench::CommandType::StreamOff, 0},
    };

    const auto decision = lidar::arbitrate_cycle(
        false, lidar::ControlSource::None, true, lidar::ToggleAction::Start,
        false, false, commands, 2);
    EXPECT_EQ(decision.stop, lidar::StopRequest::StreamOff);
    EXPECT_EQ(decision.command_index, 1);
    EXPECT_FALSE(decision.start_from_ps4);
    EXPECT_TRUE(decision.suppress_queued_commands);
}

TEST(LidarPs4Control, HardwareInterlockSuppressesCircleStartInSameCycle) {
    const auto decision = lidar::arbitrate_cycle(
        true, lidar::ControlSource::Ps4, true, lidar::ToggleAction::Start,
        false, true, nullptr, 0);
    EXPECT_EQ(decision.stop, lidar::StopRequest::HardwareInterlock);
    EXPECT_FALSE(decision.start_from_ps4);
    EXPECT_TRUE(decision.suppress_queued_commands);
}

TEST(LidarPs4Control, CircleHeldThroughSuppressedStartDoesNotRestartLater) {
    lidar::CircleToggle toggle;
    EXPECT_EQ(toggle.update(true, false, false), lidar::ToggleAction::None);
    const auto press = toggle.update(true, true, false);
    ASSERT_EQ(press, lidar::ToggleAction::Start);

    const auto stop = lidar::arbitrate_cycle(
        false, lidar::ControlSource::None, true, press, true, false,
        nullptr, 0);
    EXPECT_EQ(stop.stop, lidar::StopRequest::Usb);
    EXPECT_FALSE(stop.start_from_ps4);
    EXPECT_TRUE(stop.suppress_queued_commands);

    const auto held = toggle.update(true, true, false);
    EXPECT_EQ(held, lidar::ToggleAction::None);
    const auto next_cycle = lidar::arbitrate_cycle(
        false, lidar::ControlSource::None, true, held, false, false,
        nullptr, 0);
    EXPECT_FALSE(next_cycle.start_from_ps4);
}

TEST(LidarControlOwner, WifiIsANamedSource) {
    EXPECT_STREQ(lidar::control_source_name(lidar::ControlSource::Wifi), "wifi");
}

TEST(LidarControlOwner, HeartbeatTimeoutAndReasonDependOnSource) {
    EXPECT_EQ(lidar::heartbeat_timeout_ms(lidar::ControlSource::Usb), 4000u);
    EXPECT_EQ(lidar::heartbeat_timeout_ms(lidar::ControlSource::Ps4), 4000u);
    EXPECT_EQ(lidar::heartbeat_timeout_ms(lidar::ControlSource::Wifi), 10000u);
    EXPECT_STREQ(lidar::heartbeat_reason(lidar::ControlSource::Usb), "host_heartbeat_timeout");
    EXPECT_STREQ(lidar::heartbeat_reason(lidar::ControlSource::Wifi), "wifi_heartbeat_timeout");
}

TEST(LidarControlOwner, OnlyTheWifiOwnerRefreshesAWifiRun) {
    lidar::Policy policy(lidar::effective_max_duty(0, true));
    ASSERT_TRUE(policy.start(0, true, false));
    EXPECT_FALSE(lidar::refresh_heartbeat_if_owned(
        policy, lidar::ControlSource::Wifi, lidar::ControlSource::Usb, 100));
    EXPECT_TRUE(lidar::refresh_heartbeat_if_owned(
        policy, lidar::ControlSource::Wifi, lidar::ControlSource::Wifi, 100));
    EXPECT_FALSE(lidar::start_permitted(true, lidar::ControlSource::Wifi,
                                        lidar::ControlSource::Ps4));
}
