#include <gtest/gtest.h>
#include <string>

#include "drive_link/session.h"

namespace {
using namespace drive_link;

constexpr char kSecret[] = "0123456789abcdef0123456789abcdef";
constexpr uint32_t kBoot = 0xaabbccdd, kSession = 0x11223344;
constexpr Peer kPeer{0x01020304, 9876};

std::string hex(const uint8_t* bytes, size_t size) {
    constexpr char digits[] = "0123456789abcdef";
    std::string result;
    for (size_t i = 0; i < size; ++i) {
        result += digits[bytes[i] >> 4];
        result += digits[bytes[i] & 15];
    }
    return result;
}

class DriveLink : public ::testing::Test {
protected:
    // Exercise a zero draw and a collision with the session being replaced.
    static unsigned draw;
    static uint32_t random_id() {
        static constexpr uint32_t ids[] = {0, kSession, kSession, 0x55667788};
        return ids[draw++ % 4];
    }

    static unsigned nonce_draw;
    static void robot_nonce(uint8_t* out, size_t size) {
        for (size_t i = 0; i < size; ++i) out[i] = uint8_t(0x80 + 16 * nonce_draw + i);
        ++nonce_draw;
    }

    void SetUp() override { draw = nonce_draw = 0; }

    Datagram make(Type type, uint32_t id, uint32_t seq) {
        Datagram packet;
        uint8_t* p = packet.payload();
        if (type == Type::Hello) {
            for (uint8_t i = 0; i < 16; ++i) p[i] = i;
        } else if (type == Type::Cmd) {
            put_float(p, 0.1f);
            put_float(p + 4, -0.05f);
            put_float(p + 8, 0.3f);
        }
        packet.seal(key, type, id, seq);
        return packet;
    }

    Received deliver(const Datagram& packet, Peer source = kPeer, uint64_t now_ms = 1234) {
        return session.receive(packet.bytes, packet.size, source, now_ms, reply, channel);
    }

    // Answer the robot's CHALLENGE the way the bridge does.
    Datagram join_for(const Datagram& challenge) {
        Datagram packet;
        std::memcpy(packet.payload(), challenge.payload(), 32);
        packet.seal(key, Type::Join, 0, 1);
        return packet;
    }

    Received connect(Peer source = kPeer) {
        if (deliver(make(Type::Hello, 0, 1), source) != Received::Challenge) return Received::Dropped;
        return deliver(join_for(reply), source);
    }

    HmacSha256 key{kSecret};
    Session session{kSecret, kBoot, random_id, robot_nonce};
    Datagram reply;
    RemoteMailbox<std::mutex> channel;
};
unsigned DriveLink::draw = 0;
unsigned DriveLink::nonce_draw = 0;

TEST_F(DriveLink, HandshakeAndCmdMatchPublishedGoldenVectors) {
    const auto hello = make(Type::Hello, 0, 1);
    EXPECT_EQ(hex(hello.bytes, hello.size),
        "4f52434404010000000000000100000010000000000102030405060708090a0b0c0d0e0f"
        "76c23926fccc54fc95fc6f8bfc2f16c40d503c2c21400bd0a91c9da9fecb0c4c");
    ASSERT_EQ(deliver(hello), Received::Challenge);
    EXPECT_EQ(hex(reply.bytes, reply.size),
        "4f52434404070000000000000100000020000000000102030405060708090a0b0c0d0e0f"
        "808182838485868788898a8b8c8d8e8f"
        "3b9a4e88d5eae9c23bccee403b1082da47f25ef63b5c631ca062d334d41c45e0");
    const auto join = join_for(reply);
    EXPECT_EQ(hex(join.bytes, join.size),
        "4f52434404080000000000000100000020000000000102030405060708090a0b0c0d0e0f"
        "808182838485868788898a8b8c8d8e8f"
        "d75a1725d172c98f8297f061bd4c71079b25c07f167463bb9bac216b8bb3ced8");
    const auto cmd = make(Type::Cmd, kSession, 7);
    EXPECT_EQ(hex(cmd.bytes, cmd.size),
        "4f52434404030000443322110700000010000000cdcccc3dcdcc4cbd9a99993e00000000"
        "ec271c6764ecba848c064e1251107ac362a4f54fa7e0d69b0a85f26b2eed4be2");
}

TEST_F(DriveLink, OlderVersionCommandIsMalformedAndCannotReachTheMailbox) {
    ASSERT_EQ(connect(), Received::Welcome);
    channel.take();
    auto old = make(Type::Cmd, kSession, 2);
    old.bytes[4] = 1;
    put_u16(old.bytes + 16, 12);
    old.size = kHeaderSize + 12 + kTagSize;
    key.sign(old.bytes, old.size - kTagSize, old.bytes + old.size - kTagSize);
    EXPECT_EQ(authenticate(key, old.bytes, old.size), PacketStatus::Malformed);
    EXPECT_EQ(deliver(old), Received::Dropped);
    EXPECT_EQ(session.counters().malformed, 1u);
    EXPECT_EQ(channel.take().latest.seq, 0u);
}

TEST_F(DriveLink, ExtraBufferRequestsAreAuthenticatedBoundedAndNotReplayed) {
    ASSERT_EQ(connect(), Received::Welcome);
    channel.take();
    auto query = make(Type::GetBuffer, kSession, 2);
    EXPECT_EQ(deliver(query, {kPeer.ip, 1}), Received::Dropped);
    EXPECT_EQ(deliver(query), Received::BufferStatusRequested);
    EXPECT_EQ(deliver(query), Received::Dropped);
    Datagram set;
    set.payload()[0] = 1;
    set.payload()[1] = 21;
    set.seal(key, Type::SetBuffer, kSession, 3);
    EXPECT_EQ(deliver(set), Received::Dropped);
    EXPECT_FALSE(channel.take().set_buffer);
    set.payload()[1] = 15;
    set.seal(key, Type::SetBuffer, kSession, 4);
    ASSERT_EQ(deliver(set), Received::Command);
    const auto input = channel.take();
    EXPECT_TRUE(input.set_buffer);
    EXPECT_TRUE(input.buffer_enabled);
    EXPECT_EQ(input.buffer_cm, 15);
    EXPECT_EQ(input.buffer_session, kSession);
    EXPECT_FALSE(input.arm);
    EXPECT_EQ(deliver(set), Received::Dropped);
    EXPECT_FALSE(channel.take().set_buffer);
}

TEST_F(DriveLink, WelcomeEchoesNonceAndAdvertisesFirmwareLimits) {
    ASSERT_EQ(connect(), Received::Welcome);
    EXPECT_EQ(session.id(), kSession);
    EXPECT_EQ(hex(reply.bytes, reply.size),
        "4f52434404020000443322110100000020000000000102030405060708090a0b0c0d0e0f"
        "ddccbbaa3333b33e9a99993fc800e803"
        "cfe23ee4b74f96952d1139a28c858e59d9913f3cdaf7449a389b24a082abc3ee");
}

TEST_F(DriveLink, AutoFlagTravelsWithTheCommandThroughTheMailbox) {
    ASSERT_EQ(connect(), Received::Welcome);
    channel.take();
    auto cmd = make(Type::Cmd, kSession, 2);
    cmd.payload()[12] = 1;
    cmd.seal(key, Type::Cmd, kSession, 2);
    EXPECT_EQ(cmd.bytes[4], 4);
    EXPECT_EQ(read_u16(cmd.bytes + 16), 16);
    EXPECT_EQ(cmd.payload()[13], 0);
    EXPECT_EQ(cmd.payload()[14], 0);
    EXPECT_EQ(cmd.payload()[15], 0);
    ASSERT_EQ(deliver(cmd), Received::Command);
    EXPECT_TRUE(session.latest_command().auto_mode);
    ASSERT_EQ(deliver(make(Type::Arm, kSession, 3)), Received::Command);
    ASSERT_EQ(deliver(make(Type::Cmd, kSession, 4)), Received::Command);
    const auto input = channel.take();
    EXPECT_TRUE(input.before_arm.auto_mode);
    EXPECT_FALSE(input.latest.auto_mode);
    EXPECT_FLOAT_EQ(input.before_arm.twist.vx, .1f);
    EXPECT_EQ(input.before_arm.seq, 2u);
    EXPECT_EQ(input.latest.seq, 4u);
}

TEST_F(DriveLink, OdometryRequiredFlagTravelsWithTheCommand) {
    ASSERT_EQ(connect(), Received::Welcome);
    channel.take();
    auto cmd = make(Type::Cmd, kSession, 2);
    cmd.payload()[12] = 2;
    cmd.seal(key, Type::Cmd, kSession, 2);
    ASSERT_EQ(deliver(cmd), Received::Command);
    EXPECT_TRUE(session.latest_command().odom_required);
    EXPECT_FALSE(session.latest_command().auto_mode);
    const auto input = channel.take();
    EXPECT_TRUE(input.latest.odom_required);
    EXPECT_FALSE(input.latest.auto_mode);
}

TEST_F(DriveLink, AuthenticatedSourceRequestIsForwardedToTheControlMailbox) {
    ASSERT_EQ(connect(), Received::Welcome);
    channel.take();
    auto source = make(Type::SetSource, kSession, 2);
    source.payload()[0] = 1;
    source.seal(key, Type::SetSource, kSession, 2);

    EXPECT_EQ(source.bytes[4], 4);
    EXPECT_EQ(read_u16(source.bytes + 16), 1);
    ASSERT_EQ(deliver(source), Received::Command);
    const auto input = channel.take();
    EXPECT_TRUE(input.set_source);
    EXPECT_EQ(input.source, ControlSource::Ps4);
}

TEST_F(DriveLink, FirmwareStateReportsActualSourceAndPs4Availability) {
    ASSERT_EQ(connect(), Received::Welcome);
    TelemetrySnapshot snapshot{};
    snapshot.stale = false;
    snapshot.ps4_active = true;
    snapshot.ps4_receiver_ready = true;
    snapshot.ps4_connected = true;
    snapshot.remote.session = kSession;
    snapshot.remote.selected_source = ControlSource::Ps4;

    ASSERT_TRUE(session.state(snapshot, 1234, reply));

    EXPECT_EQ(reply.payload()[12], 4u | 32u | 64u | 128u);
}

TEST(RemoteLeaseSource, RvizRemainsAuthoritativeWhenPS4InputIsActive) {
    RemoteLease lease;
    RemoteInput replaced{};
    replaced.session = 1;
    replaced.replaced = true;
    lease.update(replaced, 100, true, false, 0);

    RemoteInput arm{};
    arm.before_arm = RemoteCommand(1, 101, {});
    arm.arm = true;
    arm.arm_ms = 101;
    arm.latest = RemoteCommand(2, 102, {0.1f, 0.0f, 0.0f});
    lease.update(arm, 102, true, false, 0);

    RemoteInput command{};
    command.latest = RemoteCommand(3, 103, {0.1f, 0.0f, 0.0f});
    lease.update(command, 103, true, true, 103);

    EXPECT_EQ(lease.status().selected_source, ControlSource::Rviz);
    EXPECT_TRUE(lease.status().armed);
    EXPECT_TRUE(lease.status().motion_enabled);
}

TEST(RemoteLeaseSource, Ps4SelectionBlocksOldAndNewRemoteMotion) {
    RemoteLease lease;
    RemoteInput replaced{};
    replaced.session = 1;
    replaced.replaced = true;
    lease.update(replaced, 100, true, false, 0);
    RemoteInput select{};
    select.set_source = true;
    select.source = ControlSource::Ps4;
    lease.update(select, 101, true, false, 0);
    EXPECT_EQ(lease.status().selected_source, ControlSource::Ps4);

    RemoteInput arm{};
    arm.before_arm = RemoteCommand(1, 102, {});
    arm.arm = true;
    arm.arm_ms = 102;
    arm.latest = RemoteCommand(2, 103, {0.1f, 0.0f, 0.0f});
    lease.update(arm, 103, true, false, 0);

    EXPECT_FALSE(lease.status().armed);
    EXPECT_FALSE(lease.status().motion_enabled);
    EXPECT_FLOAT_EQ(lease.output().vx, 0.0f);
}

TEST_F(DriveLink, NonzeroReservedCommandBitsRevokeTheOwnerLease) {
    ASSERT_EQ(connect(), Received::Welcome);
    channel.take();
    uint32_t seq = 1;
    for (unsigned offset = 12; offset < 16; ++offset) {
        auto cmd = make(Type::Cmd, kSession, ++seq);
        cmd.payload()[offset] = offset == 12 ? 4 : 1;  // bits 0-1 are flags
        cmd.seal(key, Type::Cmd, kSession, seq);
        EXPECT_EQ(deliver(cmd), Received::InvalidCommand);
        EXPECT_TRUE(channel.take().invalid);
        EXPECT_EQ(session.latest_command().seq, 0u);
    }
}

TEST_F(DriveLink, StateAutoBitMirrorsTheActualLeaseAndClearsForStaleOrReplacedState) {
    RemoteLease lease;
    ASSERT_EQ(connect(), Received::Welcome);
    lease.update(channel.take(), 1234, true, false, 0);
    auto cmd = make(Type::Cmd, kSession, 2);
    std::memset(cmd.payload(), 0, 16);
    cmd.payload()[12] = 1;
    cmd.seal(key, Type::Cmd, kSession, 2);
    ASSERT_EQ(deliver(cmd), Received::Command);
    ASSERT_EQ(deliver(make(Type::Arm, kSession, 3)), Received::Command);
    lease.update(channel.take(), 1234, true, false, 0);
    TelemetrySnapshot snapshot{};
    snapshot.stale = false;
    snapshot.remote = lease.status();
    ASSERT_TRUE(session.state(snapshot, 1234, reply));
    EXPECT_EQ(reply.payload()[12], 25);
    lease.update({}, 1433, true, false, 0);
    snapshot.remote = lease.status();
    ASSERT_TRUE(session.state(snapshot, 1433, reply));
    EXPECT_EQ(reply.payload()[12] & 16, 16);
    lease.update({}, 1434, true, false, 0);
    snapshot.remote = lease.status();
    ASSERT_TRUE(session.state(snapshot, 1434, reply));
    EXPECT_EQ(reply.payload()[12], 1);
    cmd.seal(key, Type::Cmd, kSession, 4);
    ASSERT_EQ(session.receive(cmd.bytes, cmd.size, kPeer, 1474, reply, channel), Received::Command);
    lease.update(channel.take(), 1474, true, false, 0);
    snapshot.remote = lease.status();
    ASSERT_TRUE(snapshot.remote.auto_locked);
    snapshot.stale = true;
    ASSERT_TRUE(session.state(snapshot, 1474, reply));
    EXPECT_EQ(reply.payload()[12], 0);
    snapshot.stale = false;
    ASSERT_EQ(connect(), Received::Welcome);
    ASSERT_TRUE(session.state(snapshot, 1234, reply));
    EXPECT_EQ(reply.payload()[12], 0);
    lease.disarm(RemoteReason::Ps4EStop);
    snapshot.remote = lease.status();
    snapshot.remote.session = session.id();
    ASSERT_TRUE(session.state(snapshot, 1234, reply));
    EXPECT_EQ(reply.payload()[12], 0);
    EXPECT_EQ(reply.payload()[13], 10);
}

TEST_F(DriveLink, OdomFaultReasonRoundTripsThroughAuthenticatedState) {
    RemoteLease lease;
    ASSERT_EQ(connect(), Received::Welcome);
    lease.update(channel.take(), 1234, true, false, 0);
    auto cmd = make(Type::Cmd, kSession, 2);
    std::memset(cmd.payload(), 0, 16);
    cmd.payload()[12] = 1;
    cmd.seal(key, Type::Cmd, kSession, 2);
    ASSERT_EQ(deliver(cmd), Received::Command);
    ASSERT_EQ(deliver(make(Type::Arm, kSession, 3)), Received::Command);
    lease.update(channel.take(), 1234, true, false, 0);
    ASSERT_TRUE(lease.status().auto_locked);
    lease.update({}, 1235, true, false, 0, false, false);
    ASSERT_EQ(lease.status().reason, RemoteReason::OdomFault);
    TelemetrySnapshot snapshot{};
    snapshot.stale = false;
    snapshot.remote = lease.status();
    ASSERT_TRUE(session.state(snapshot, 1235, reply));
    EXPECT_EQ(authenticate(key, reply.bytes, reply.size), PacketStatus::Valid);
    EXPECT_EQ(reply.bytes[4], 4);
    EXPECT_EQ(read_u16(reply.bytes + 16), 44);
    EXPECT_EQ(reply.payload()[12], 0);
    EXPECT_EQ(reply.payload()[13], 11);
    EXPECT_EQ(static_cast<RemoteReason>(reply.payload()[13]), RemoteReason::OdomFault);
}

TEST_F(DriveLink, RejectsBadTagsAndMalformedFramesBeforeBinding) {
    const auto good = make(Type::Hello, 0, 1);
    for (size_t i = good.size - kTagSize; i < good.size; ++i) {
        auto bad = good;
        bad.bytes[i] ^= 1;
        EXPECT_EQ(deliver(bad), Received::Dropped);
    }
    EXPECT_EQ(session.counters().bad_tag, 32u);
    // Re-sign each invalid header so authentication alone cannot satisfy the test.
    for (size_t offset : {0, 4, 5, 6, 16, 18}) {
        auto bad = good;
        bad.bytes[offset] ^= 0x80;
        key.sign(bad.bytes, bad.size - kTagSize, bad.bytes + bad.size - kTagSize);
        EXPECT_EQ(deliver(bad), Received::Dropped);
    }
    uint8_t oversized[kMaxDatagram + 1]{};
    std::memcpy(oversized, good.bytes, good.size);
    EXPECT_EQ(session.receive(oversized, sizeof(oversized), kPeer, 0, reply, channel), Received::Dropped);
    EXPECT_EQ(session.receive(good.bytes, 19, kPeer, 0, reply, channel), Received::Dropped);
    EXPECT_EQ(session.receive(good.bytes, good.size - 1, kPeer, 0, reply, channel), Received::Dropped);
    EXPECT_EQ(deliver(make(Type::Hello, 1, 1)), Received::Dropped);
    EXPECT_EQ(deliver(make(Type::Hello, 0, 2)), Received::Dropped);
    EXPECT_EQ(session.counters().malformed, 11u);
    EXPECT_EQ(session.id(), 0u);
    EXPECT_FALSE(session.state({}, 1240, reply));
}

TEST_F(DriveLink, CommandsRequireBoundPeerSessionAndIncreasingSequence) {
    ASSERT_EQ(connect(), Received::Welcome);
    const auto cmd = make(Type::Cmd, kSession, 7);
    EXPECT_EQ(deliver(cmd, {kPeer.ip + 1, kPeer.port}), Received::Dropped);
    EXPECT_EQ(deliver(cmd, {kPeer.ip, kPeer.port + 1}), Received::Dropped);
    EXPECT_EQ(deliver(make(Type::Cmd, kSession + 1, 7)), Received::Dropped);
    EXPECT_EQ(session.counters().wrong_session_or_peer, 3u);
    EXPECT_EQ(session.latest_command().seq, 0u);
    ASSERT_EQ(deliver(cmd), Received::Command);
    const Command saved = session.latest_command();
    EXPECT_EQ(saved.session, kSession);
    EXPECT_EQ(saved.type, Type::Cmd);
    EXPECT_EQ(saved.seq, 7u);
    EXPECT_EQ(saved.received_ms, 1234u);
    EXPECT_EQ(saved.twist.vx, 0.1f);
    EXPECT_EQ(saved.twist.vy, -0.05f);
    EXPECT_EQ(saved.twist.wz, 0.3f);
    EXPECT_EQ(deliver(make(Type::Stop, kSession, 6)), Received::Dropped);
    EXPECT_EQ(deliver(make(Type::Arm, kSession, 7)), Received::Dropped);
    EXPECT_EQ(session.counters().replay, 2u);
    EXPECT_EQ(session.latest_command().type, Type::Cmd);
    EXPECT_EQ(deliver(make(Type::Arm, kSession, 8)), Received::Command);
    EXPECT_EQ(session.latest_command().type, Type::Arm);
    EXPECT_EQ(deliver(make(Type::Stop, kSession, 9)), Received::Command);
    EXPECT_EQ(session.latest_command().type, Type::Stop);
    EXPECT_EQ(session.latest_command().seq, 9u);
    EXPECT_EQ(session.counters().accepted_commands, 3u);
}

TEST_F(DriveLink, JoinFromNewPeerReplacesPeerAndClearsMailboxAndSequences) {
    ASSERT_EQ(connect(), Received::Welcome);
    ASSERT_EQ(deliver(make(Type::Cmd, kSession, 42)), Received::Command);
    const Peer other{kPeer.ip + 1, kPeer.port + 1};
    ASSERT_EQ(connect(other), Received::Welcome);
    EXPECT_EQ(session.id(), 0x55667788u);
    EXPECT_EQ(session.peer().ip, other.ip);
    EXPECT_EQ(session.peer().port, other.port);
    EXPECT_EQ(session.latest_command().seq, 0u);
    EXPECT_EQ(deliver(make(Type::Stop, kSession, 43)), Received::Dropped);
    ASSERT_TRUE(session.state({}, 1240, reply));
    EXPECT_EQ(read_u32(reply.bytes + 12), 2u);
    EXPECT_EQ(read_u32(reply.payload() + 8), 0u);
    EXPECT_EQ(deliver(make(Type::Arm, session.id(), 1), other), Received::Dropped);
    EXPECT_EQ(deliver(make(Type::Arm, session.id(), 2), other), Received::Command);
    session.disconnect();
    EXPECT_FALSE(session.state({}, 1240, reply));
    EXPECT_EQ(session.latest_command().seq, 0u);
}

TEST_F(DriveLink, ReplayedHelloOnlyEarnsAChallengeAndLeavesTheSessionArmed) {
    ASSERT_EQ(connect(), Received::Welcome);
    ASSERT_EQ(deliver(make(Type::Cmd, kSession, 2)), Received::Command);
    ASSERT_EQ(deliver(make(Type::Arm, kSession, 3)), Received::Command);
    channel.take();
    const Peer attacker{kPeer.ip + 7, kPeer.port + 7};
    ASSERT_EQ(deliver(make(Type::Hello, 0, 1), attacker), Received::Challenge);
    EXPECT_EQ(read_u32(reply.bytes + 8), 0u);
    EXPECT_EQ(session.id(), kSession);
    EXPECT_EQ(session.peer().ip, kPeer.ip);
    EXPECT_EQ(session.peer().port, kPeer.port);
    EXPECT_EQ(session.latest_command().type, Type::Arm);
    EXPECT_FALSE(channel.take().replaced);
    EXPECT_EQ(deliver(make(Type::Cmd, kSession, 4)), Received::Command);
}

TEST_F(DriveLink, CapturedJoinCannotBeReplayed) {
    ASSERT_EQ(deliver(make(Type::Hello, 0, 1)), Received::Challenge);
    const auto join = join_for(reply);
    ASSERT_EQ(deliver(join), Received::Welcome);
    ASSERT_EQ(deliver(make(Type::Cmd, kSession, 2)), Received::Command);
    EXPECT_EQ(deliver(join), Received::Dropped);
    const Peer attacker{kPeer.ip + 7, kPeer.port + 7};
    ASSERT_EQ(deliver(make(Type::Hello, 0, 1), attacker), Received::Challenge);
    EXPECT_EQ(deliver(join, attacker), Received::Dropped);
    EXPECT_EQ(session.counters().replay, 2u);
    EXPECT_EQ(session.id(), kSession);
    EXPECT_EQ(session.peer().ip, kPeer.ip);
    EXPECT_EQ(session.latest_command().seq, 2u);
}

TEST_F(DriveLink, JoinNeedsTheLatestChallengeFromTheSamePeerWithinOneSecond) {
    Datagram unsolicited;
    for (uint8_t i = 0; i < 32; ++i) unsolicited.payload()[i] = i;
    unsolicited.seal(key, Type::Join, 0, 1);
    EXPECT_EQ(deliver(unsolicited), Received::Dropped);

    ASSERT_EQ(deliver(make(Type::Hello, 0, 1)), Received::Challenge);
    const auto first = join_for(reply);
    EXPECT_EQ(deliver(first, {kPeer.ip, kPeer.port + 1}), Received::Dropped);
    auto wrong_client = first;
    wrong_client.payload()[0] ^= 1;
    wrong_client.seal(key, Type::Join, 0, 1);
    EXPECT_EQ(deliver(wrong_client), Received::Dropped);
    EXPECT_EQ(deliver(first, kPeer, 1234 + 1001), Received::Dropped);
    EXPECT_EQ(session.counters().replay, 4u);

    auto bad_header = first;
    bad_header.seal(key, Type::Join, 0, 2);
    EXPECT_EQ(deliver(bad_header), Received::Dropped);
    bad_header.seal(key, Type::Join, 5, 1);
    EXPECT_EQ(deliver(bad_header), Received::Dropped);
    EXPECT_EQ(session.counters().malformed, 2u);

    ASSERT_EQ(deliver(make(Type::Hello, 0, 1), kPeer, 2000), Received::Challenge);
    const auto second = join_for(reply);
    EXPECT_EQ(deliver(first, kPeer, 2000), Received::Dropped);
    EXPECT_EQ(session.id(), 0u);
    EXPECT_EQ(deliver(second, kPeer, 3000), Received::Welcome);
    EXPECT_EQ(session.id(), kSession);
}

TEST_F(DriveLink, StateMatchesAuthenticatedWireBytesAndClearsStaleFlags) {
    ASSERT_EQ(connect(), Received::Welcome);
    auto cmd = make(Type::Cmd, kSession, 7);
    ASSERT_EQ(deliver(cmd), Received::Command);
    ASSERT_EQ(deliver(cmd), Received::Dropped);
    cmd.bytes[kHeaderSize] ^= 1;
    ASSERT_EQ(deliver(cmd), Received::Dropped);
    ASSERT_EQ(deliver(make(Type::Arm, kSession, 8)), Received::Command);
    TelemetrySnapshot snapshot{};
    snapshot.captured_at_us = 0x04030201;
    snapshot.stale = false;
    snapshot.odometry.valid = true;
    snapshot.ps4_connected = true;
    snapshot.ps4_active = true;
    snapshot.remote.session = kSession;
    snapshot.remote.reason = RemoteReason::NotArmed;
    snapshot.odometry.pose = {1, -2, 0.5f};
    snapshot.odometry.body_velocity = {-0.25f, 0.125f, -1};
    ASSERT_TRUE(session.state(snapshot, 1240, reply));
    EXPECT_EQ(hex(reply.bytes, reply.size),
        "4f5243440406000044332211020000002c000000ddccbbaa010203040700000086020600"
        "0000803f000000c00000003f000080be0000003e000080bf01000100"
        "9f7b4bd276efd53b176fc2cffa6d615dc437e1d997a7e36c323472fd42a3177a");
    snapshot.ps4_active = false;
    ASSERT_TRUE(session.state(snapshot, 1240, reply));
    EXPECT_EQ(reply.payload()[12], 0x82u);
    snapshot.stale = true;
    ASSERT_TRUE(session.state(snapshot, 1240, reply));
    EXPECT_EQ(reply.payload()[12], 0u);
}

TEST_F(DriveLink, AuthenticatedEventsReachTheLeaseInControlCycleOrder) {
    RemoteLease lease;
    auto cycle = [&] { lease.update(channel.take(), 1234, true, false, 0); };
    ASSERT_EQ(connect(), Received::Welcome);
    cycle();
    EXPECT_EQ(lease.status().reason, RemoteReason::SessionReplaced);
    auto zero = make(Type::Cmd, kSession, 2);
    std::memset(zero.payload(), 0, 12);
    zero.seal(key, Type::Cmd, kSession, 2);
    ASSERT_EQ(deliver(zero), Received::Command);
    ASSERT_EQ(deliver(make(Type::Arm, kSession, 3)), Received::Command);
    ASSERT_EQ(deliver(make(Type::Cmd, kSession, 4)), Received::Command);
    cycle();
    EXPECT_TRUE(lease.status().motion_enabled);
    ASSERT_EQ(deliver(make(Type::Stop, kSession, 5)), Received::Command);
    ASSERT_EQ(deliver(make(Type::Cmd, kSession, 6)), Received::Command);
    cycle();
    EXPECT_FALSE(lease.status().armed);
    EXPECT_EQ(lease.status().reason, RemoteReason::OperatorStop);
    auto invalid = make(Type::Cmd, kSession, 7);
    put_float(invalid.payload(), std::numeric_limits<float>::quiet_NaN());
    invalid.seal(key, Type::Cmd, kSession, 7);
    ASSERT_EQ(deliver(invalid), Received::InvalidCommand);
    ASSERT_EQ(deliver(make(Type::Cmd, kSession, 8)), Received::Command);
    cycle();
    EXPECT_EQ(lease.status().reason, RemoteReason::InvalidCommand);
}

TEST_F(DriveLink, StateReportsOnlyTheCurrentControlLease) {
    ASSERT_EQ(connect(), Received::Welcome);
    TelemetrySnapshot snapshot{};
    snapshot.stale = false;
    snapshot.remote.session = kSession;
    ASSERT_TRUE(session.state(snapshot, 1240, reply));
    EXPECT_EQ(reply.payload()[12], 0);
    EXPECT_EQ(read_u16(reply.payload() + 14), 0xffff);
    ASSERT_EQ(deliver(make(Type::Cmd, kSession, 2)), Received::Command);
    snapshot.remote = {kSession, 6, RemoteReason::None, true, true};
    ASSERT_TRUE(session.state(snapshot, 1240, reply));
    EXPECT_EQ(reply.payload()[12], 9);
    EXPECT_EQ(reply.payload()[13], 0);
    EXPECT_EQ(read_u16(reply.payload() + 14), 6);
    snapshot.remote.reason = RemoteReason::LeaseStop;
    snapshot.remote.motion_enabled = false;
    ASSERT_TRUE(session.state(snapshot, 1434, reply));
    EXPECT_EQ(reply.payload()[12], 1);
    EXPECT_EQ(reply.payload()[13], 3);
    EXPECT_EQ(read_u16(reply.payload() + 14), 200);
    snapshot.stale = true;
    ASSERT_TRUE(session.state(snapshot, 100000, reply));
    EXPECT_EQ(reply.payload()[12], 0);
    EXPECT_EQ(reply.payload()[13], 8);
    EXPECT_EQ(read_u16(reply.payload() + 14), 0xfffe);
    ASSERT_EQ(connect(), Received::Welcome);
    snapshot.stale = false;
    ASSERT_TRUE(session.state(snapshot, 100001, reply));
    EXPECT_EQ(reply.payload()[12], 0);
    EXPECT_EQ(reply.payload()[13], 7);
    EXPECT_EQ(read_u16(reply.payload() + 14), 0xffff);
}

TEST_F(DriveLink, InvalidOwnerCommandRevokesWithoutAdvancingLastValidCmd) {
    ASSERT_EQ(connect(), Received::Welcome);
    ASSERT_EQ(deliver(make(Type::Cmd, kSession, 2)), Received::Command);
    auto bad = make(Type::Cmd, kSession, 3);
    put_float(bad.payload(), std::numeric_limits<float>::infinity());
    bad.seal(key, Type::Cmd, kSession, 3);
    EXPECT_EQ(deliver(bad, {kPeer.ip, 1}), Received::Dropped);
    EXPECT_EQ(deliver(bad), Received::InvalidCommand);
    EXPECT_EQ(deliver(bad), Received::Dropped);
    auto malformed = make(Type::Cmd, kSession, 4);
    put_u16(malformed.bytes + 16, 8);
    EXPECT_EQ(deliver(malformed), Received::Dropped);
    key.sign(malformed.bytes, malformed.size - kTagSize, malformed.bytes + malformed.size - kTagSize);
    EXPECT_EQ(deliver(malformed), Received::InvalidCommand);
    EXPECT_EQ(deliver(malformed), Received::Dropped);
    ASSERT_TRUE(session.state({}, 1334, reply));
    EXPECT_EQ(read_u32(reply.payload() + 8), 2u);
    EXPECT_EQ(read_u16(reply.payload() + 14), 100u);
}

TEST(DriveLinkHmac, LongSecretAndTwoBlockPaddingMatchReference) {
    HmacSha256 key(std::string(80, 'x').c_str());
    uint8_t data[60], tag[32];
    for (uint8_t i = 0; i < sizeof(data); ++i) data[i] = i;
    key.sign(data, sizeof(data), tag);
    EXPECT_EQ(hex(tag, sizeof(tag)), "82af4499368007b8085112d962254b8a312d1af88237f4017da58682c64d116a");
}

}  // namespace
