#include <gtest/gtest.h>
#include <limits>
#include <mutex>

#include "teleop/remote_mailbox.h"

namespace {
class RemoteLeaseTest : public ::testing::Test {
protected:
    RemoteMailbox<std::mutex> box;
    RemoteLease lease;
    uint32_t seq = 1;
    void tick(uint64_t ms, bool safe = true, bool ps4 = false, bool odom_ok = true) {
        lease.update(box.take(), ms, safe, ps4, ms, false, odom_ok);
    }
    void cmd(uint64_t ms, TwistCmd twist = {}, bool auto_mode = false) {
        box.command({++seq, ms, twist, auto_mode});
    }
    void start(uint64_t ms = 100) {
        box.replace_session(17);
        tick(ms);
        cmd(ms);
        box.arm(ms);
        tick(ms);
        ASSERT_TRUE(lease.status().armed);
    }
};

TEST_F(RemoteLeaseTest, BootAndSessionReplacementDiscardAuthority) {
    EXPECT_FALSE(lease.status().armed);
    EXPECT_EQ(lease.status().reason, RemoteReason::Boot);
    EXPECT_EQ(lease.status().age_ms, 0xffff);
    start();
    box.replace_session(18);
    tick(120);
    EXPECT_FALSE(lease.status().armed);
    EXPECT_EQ(lease.status().reason, RemoteReason::SessionReplaced);
    EXPECT_EQ(lease.status().age_ms, 0xffff);
    box.arm(121);
    tick(121);
    EXPECT_FALSE(lease.status().armed);
}

TEST_F(RemoteLeaseTest, ArmRequiresPrecedingFreshZeroInPacketOrder) {
    box.replace_session(17);
    tick(90);
    box.arm(100);
    cmd(101);
    tick(102);
    EXPECT_FALSE(lease.status().armed);
    cmd(120, {0, 0, .01f});
    box.arm(121);
    cmd(122);
    tick(125);
    EXPECT_FALSE(lease.status().armed);
    box.arm(323);
    tick(323);
    EXPECT_FALSE(lease.status().armed);
    cmd(330);
    box.arm(530);
    tick(530);
    EXPECT_TRUE(lease.status().armed);
    EXPECT_EQ(lease.status().reason, RemoteReason::LeaseStop);
}

TEST_F(RemoteLeaseTest, TimeoutBoundariesAndRecoveryUseReceiptTime) {
    start();
    cmd(120, {.1f, 0, 0});
    tick(120);
    tick(319);
    EXPECT_TRUE(lease.status().motion_enabled);
    EXPECT_EQ(lease.status().age_ms, 199);
    EXPECT_GT(lease.output().vx, 0);
    tick(320);
    EXPECT_FALSE(lease.status().motion_enabled);
    EXPECT_TRUE(lease.status().armed);
    EXPECT_EQ(lease.status().reason, RemoteReason::LeaseStop);
    EXPECT_FLOAT_EQ(lease.output().vx, 0);
    cmd(340, {.1f, 0, 0});
    tick(340);
    EXPECT_FLOAT_EQ(lease.output().vx, .01f);
    tick(1339);
    EXPECT_TRUE(lease.status().armed);
    EXPECT_EQ(lease.status().age_ms, 999);
    tick(1340);
    EXPECT_FALSE(lease.status().armed);
    EXPECT_EQ(lease.status().reason, RemoteReason::LeaseDisarm);
    cmd(1350, {.1f, 0, 0});
    tick(1350);
    EXPECT_FALSE(lease.status().armed);
    EXPECT_FLOAT_EQ(lease.output().vx, 0);
}

TEST_F(RemoteLeaseTest, NewPacketAtDisarmDeadlineCannotRefreshExpiredLease) {
    start();
    cmd(1100, {.1f, 0, 0});
    tick(1100);
    EXPECT_FALSE(lease.status().armed);
    EXPECT_EQ(lease.status().reason, RemoteReason::LeaseDisarm);
}

TEST_F(RemoteLeaseTest, AutoRequiresAnArmedHealthyFreshMotionLease) {
    box.replace_session(17);
    tick(100);
    cmd(120, {}, true);
    tick(120);
    EXPECT_FALSE(lease.status().auto_locked);
    box.arm(120);
    tick(120);
    ASSERT_TRUE(lease.status().armed);
    EXPECT_TRUE(lease.status().motion_enabled);
    EXPECT_TRUE(lease.status().auto_locked);
    cmd(319, {.1f, 0, 0}, true);
    tick(319);
    EXPECT_TRUE(lease.status().auto_locked);
    cmd(519, {.1f, 0, 0}, true);
    tick(519);
    EXPECT_FALSE(lease.status().armed);
    EXPECT_FALSE(lease.status().motion_enabled);
    EXPECT_FALSE(lease.status().auto_locked);
    EXPECT_EQ(lease.status().reason, RemoteReason::LeaseStop);
    cmd(539, {}, true);
    tick(539);
    EXPECT_FALSE(lease.status().armed);
    EXPECT_FALSE(lease.status().auto_locked);
    cmd(560, {});
    box.arm(560);
    cmd(560, {.1f, 0, 0}, true);
    tick(560);
    EXPECT_TRUE(lease.status().armed);
    EXPECT_TRUE(lease.status().auto_locked);
    tick(580, false);
    EXPECT_FALSE(lease.status().auto_locked);
    EXPECT_EQ(lease.status().reason, RemoteReason::Interlock);
}

TEST_F(RemoteLeaseTest, LateAutoPacketDisarmsBeforeReplacingExpiredCommand) {
    start();
    cmd(140, {.1f, 0, 0}, true);
    tick(140);
    ASSERT_TRUE(lease.status().auto_locked);

    cmd(341, {.1f, 0, 0}, true);
    tick(350);
    EXPECT_FALSE(lease.status().armed);
    EXPECT_FALSE(lease.status().motion_enabled);
    EXPECT_FALSE(lease.status().auto_locked);
    EXPECT_EQ(lease.status().reason, RemoteReason::LeaseStop);
    EXPECT_FLOAT_EQ(lease.output().vx, 0);
}

TEST_F(RemoteLeaseTest, ZeroAutoRequestStillRequiresHealthyOdometry) {
    start();
    cmd(120, {}, true);
    tick(120, true, false, false);
    EXPECT_EQ(lease.status().reason, RemoteReason::OdomFault);
    EXPECT_FALSE(lease.status().armed);
    EXPECT_FALSE(lease.status().motion_enabled);
    EXPECT_FALSE(lease.status().auto_locked);
    EXPECT_FLOAT_EQ(lease.output().vx, 0);
    EXPECT_FLOAT_EQ(lease.output().vy, 0);
    EXPECT_FLOAT_EQ(lease.output().wz, 0);
}

TEST_F(RemoteLeaseTest, BadOdometryLeavesManualLeaseEnabled) {
    start();
    cmd(120, {.1f, 0, 0});
    tick(120, true, false, false);
    EXPECT_TRUE(lease.status().armed);
    EXPECT_TRUE(lease.status().motion_enabled);
    EXPECT_EQ(lease.status().reason, RemoteReason::None);
    EXPECT_GT(lease.output().vx, 0);
}

TEST_F(RemoteLeaseTest, ExpiredAutoRequestUsesLeaseStopDespiteBadOdometry) {
    start();
    cmd(120, {.1f, 0, 0}, true);
    tick(120);
    tick(320, true, false, false);
    EXPECT_FALSE(lease.status().armed);
    EXPECT_FALSE(lease.status().motion_enabled);
    EXPECT_FALSE(lease.status().auto_locked);
    EXPECT_EQ(lease.status().reason, RemoteReason::LeaseStop);
    EXPECT_FLOAT_EQ(lease.output().vx, 0);
}

TEST_F(RemoteLeaseTest, OdometryRequiredCommandDisarmsOnBadOdometryWithoutAutoLock) {
    start();
    box.command({++seq, 120, {.1f, 0, 0}, false, true});
    tick(120);
    EXPECT_TRUE(lease.status().motion_enabled);
    EXPECT_FALSE(lease.status().auto_locked);
    box.command({++seq, 140, {.1f, 0, 0}, false, true});
    tick(140, true, false, false);
    EXPECT_EQ(lease.status().reason, RemoteReason::OdomFault);
    EXPECT_FALSE(lease.status().armed);
    EXPECT_FLOAT_EQ(lease.output().vx, 0);
}

TEST_F(RemoteLeaseTest, RvizSelectionKeepsOdometryRequiredCommandWhenPs4Moves) {
    start();
    box.command({++seq, 120, {.1f, 0, 0}, false, true});
    tick(120, true, true);
    EXPECT_EQ(lease.status().reason, RemoteReason::None);
    EXPECT_TRUE(lease.status().armed);
    EXPECT_TRUE(lease.status().motion_enabled);
    EXPECT_FALSE(lease.status().auto_locked);
    EXPECT_GT(lease.output().vx, 0);
}

TEST_F(RemoteLeaseTest, RvizSelectionDoesNotYieldWhenAutoFlagIsCleared) {
    start();
    EXPECT_FALSE(lease.status().auto_locked);
    cmd(120, {.1f, 0, 0}, true);
    tick(120, true, true);
    ASSERT_TRUE(lease.status().auto_locked);
    EXPECT_EQ(lease.status().reason, RemoteReason::None);
    EXPECT_GT(lease.output().vx, 0);
    cmd(140, {}, false);
    tick(140, true, true);
    EXPECT_FALSE(lease.status().auto_locked);
    EXPECT_TRUE(lease.status().armed);
    EXPECT_TRUE(lease.status().motion_enabled);
    EXPECT_EQ(lease.status().reason, RemoteReason::None);
    EXPECT_FLOAT_EQ(lease.output().vx, 0);
}

TEST_F(RemoteLeaseTest, StopReplacementAndDisarmDiscardAutoAuthority) {
    start();
    cmd(120, {}, true);
    tick(120);
    ASSERT_TRUE(lease.status().auto_locked);
    box.stop();
    tick(140);
    EXPECT_FALSE(lease.status().auto_locked);
    cmd(160, {}, true);
    tick(160);
    EXPECT_FALSE(lease.status().auto_locked);
    box.arm(160);
    tick(160);
    ASSERT_TRUE(lease.status().auto_locked);
    box.replace_session(18);
    tick(180);
    EXPECT_FALSE(lease.status().auto_locked);
    cmd(200);
    box.arm(200);
    tick(200);
    EXPECT_TRUE(lease.status().armed);
    EXPECT_FALSE(lease.status().auto_locked);
    cmd(220, {}, true);
    tick(220);
    ASSERT_TRUE(lease.status().auto_locked);
    lease.disarm(RemoteReason::Interlock);
    EXPECT_FALSE(lease.status().auto_locked);
}

TEST_F(RemoteLeaseTest, MailboxKeepsTheLatestAutoFlagWhenCommandsCoalesce) {
    start();
    cmd(120, {}, true);
    cmd(121, {}, false);
    tick(140);
    EXPECT_TRUE(lease.status().motion_enabled);
    EXPECT_FALSE(lease.status().auto_locked);
    cmd(150, {}, false);
    cmd(151, {}, true);
    tick(160);
    EXPECT_TRUE(lease.status().auto_locked);
    cmd(180, {}, false);
    tick(180);
    EXPECT_TRUE(lease.status().armed);
    EXPECT_FALSE(lease.status().auto_locked);
}

TEST_F(RemoteLeaseTest, TimelyRefreshIsPreservedWhenTwoCommandsArriveBeforeTick) {
    start();
    tick(1090);
    cmd(1099, {.1f, 0, 0});
    cmd(1101, {0, .1f, 0});
    tick(1110);
    EXPECT_TRUE(lease.status().armed);
    EXPECT_EQ(lease.status().age_ms, 9);
    EXPECT_FLOAT_EQ(lease.output().vx, 0);
    EXPECT_FLOAT_EQ(lease.output().vy, .01f);
}

TEST_F(RemoteLeaseTest, RecentPs4EvenAcrossHelloVetoesArmFor125Ms) {
    start();
    tick(120, true, true);
    box.replace_session(18);
    tick(140);
    cmd(244);
    box.arm(244);
    tick(244);
    EXPECT_FALSE(lease.status().armed);
    EXPECT_EQ(lease.status().reason, RemoteReason::Ps4Takeover);
    box.arm(245);
    tick(245);
    EXPECT_TRUE(lease.status().armed);
}

TEST_F(RemoteLeaseTest, StopAndInvalidPacketsCannotBeOverwritten) {
    start();
    box.stop();
    cmd(119);
    box.arm(119);
    cmd(120, {.1f, 0, 0});
    tick(120);
    EXPECT_FALSE(lease.status().armed);
    EXPECT_EQ(lease.status().reason, RemoteReason::OperatorStop);
    EXPECT_FLOAT_EQ(lease.output().vx, 0);
    cmd(130);
    box.arm(130);
    tick(130);
    ASSERT_TRUE(lease.status().armed);
    cmd(135, {0, std::numeric_limits<float>::quiet_NaN(), 0});
    cmd(140, {.1f, 0, 0});
    tick(140);
    EXPECT_FALSE(lease.status().armed);
    EXPECT_EQ(lease.status().reason, RemoteReason::InvalidCommand);
    EXPECT_FLOAT_EQ(lease.output().vx, 0);
}

TEST_F(RemoteLeaseTest, ClampsDirectionAndYawAndOnlyRampsIncreases) {
    start();
    cmd(120, {3, 4, -2});
    tick(120);
    EXPECT_NEAR(lease.output().vx, .006, 1e-7);
    EXPECT_NEAR(lease.output().vy, .008, 1e-7);
    EXPECT_NEAR(lease.output().wz, -.03, 1e-7);
    for (unsigned ms = 140; ms <= 900; ms += 20) {
        cmd(ms, {3, 4, -2});
        tick(ms);
    }
    EXPECT_NEAR(lease.output().vx, .21, 1e-6);
    EXPECT_NEAR(lease.output().vy, .28, 1e-6);
    EXPECT_NEAR(lease.output().wz, -1.20, 1e-6);
    cmd(920, {.012f, .016f, -.05f});
    tick(920);
    EXPECT_FLOAT_EQ(lease.output().vx, .012f);
    EXPECT_FLOAT_EQ(lease.output().vy, .016f);
    EXPECT_FLOAT_EQ(lease.output().wz, -.05f);
    cmd(940, {-.1f, 0, .3f});
    tick(940);
    EXPECT_FLOAT_EQ(lease.output().vx, -.01f);
    EXPECT_FLOAT_EQ(lease.output().wz, .03f);
    cmd(960);
    tick(960);
    EXPECT_FLOAT_EQ(lease.output().vx, 0);
    EXPECT_FLOAT_EQ(lease.output().wz, 0);
}
}  // namespace
