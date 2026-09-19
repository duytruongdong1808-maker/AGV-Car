#include <gtest/gtest.h>

#include "control_loop/ps4_link.h"

TEST(Ps4PacketFreshnessTest, RequiresAPacketAndAllowsShortGaps) {
    Ps4PacketFreshness freshness;
    EXPECT_FALSE(freshness.live(1000));

    freshness.mark_packet(1000);
    EXPECT_TRUE(freshness.live(1000 + Ps4PacketFreshness::kGraceUs));
    EXPECT_FALSE(freshness.live(1000 + Ps4PacketFreshness::kGraceUs + 1));
}

TEST(Ps4PacketFreshnessTest, HandlesMicrosWrapAround) {
    Ps4PacketFreshness freshness;
    constexpr uint32_t packet_time = 0xfffffff0u;
    freshness.mark_packet(packet_time);

    EXPECT_TRUE(freshness.live(0x00000050u));
    EXPECT_FALSE(freshness.live(0x00020000u));
}

TEST(Ps4PacketFreshnessTest, ResetDropsStaleControllerState) {
    Ps4PacketFreshness freshness;
    freshness.mark_packet(1000);
    freshness.reset();
    EXPECT_FALSE(freshness.live(1001));
}
