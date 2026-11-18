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

    void SetUp() override { draw = 0; }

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

    Received deliver(const Datagram& packet, Peer source = kPeer) {
        return session.receive(packet.bytes, packet.size, source, 1234, reply, channel);
    }

    HmacSha256 key{kSecret};
    Session session{kSecret, kBoot, random_id};
    Datagram reply;
    RemoteMailbox<std::mutex> channel;
};
unsigned DriveLink::draw = 0;

TEST_F(DriveLink, HelloAndCmdMatchPublishedGoldenVectors) {
    const auto hello = make(Type::Hello, 0, 1);
    EXPECT_EQ(hex(hello.bytes, hello.size),
        "4f52434402010000000000000100000010000000000102030405060708090a0b0c0d0e0f"
        "4a4111b045087f6b32ed5b1f5ea176b52a77fd67ce4a1d6c1390e3b05bddb9ef");
    const auto cmd = make(Type::Cmd, kSession, 7);
    EXPECT_EQ(hex(cmd.bytes, cmd.size),
        "4f52434402030000443322110700000010000000cdcccc3dcdcc4cbd9a99993e00000000"
        "98d60d1e332b21c40e7e09089598d91d73a22eb131133583eb0a85d5a118da20");
}

TEST_F(DriveLink, VersionOneCommandIsMalformedAndCannotReachTheMailbox) {
    ASSERT_EQ(deliver(make(Type::Hello, 0, 1)), Received::Welcome);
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

TEST_F(DriveLink, WelcomeEchoesNonceAndAdvertisesFirmwareLimits) {
    ASSERT_EQ(deliver(make(Type::Hello, 0, 1)), Received::Welcome);
    EXPECT_EQ(session.id(), kSession);
    EXPECT_EQ(hex(reply.bytes, reply.size),
        "4f52434402020000443322110100000020000000000102030405060708090a0b0c0d0e0f"
        "ddccbbaacdcccc3d9a99993ec800e803"
        "e1511cd0555d00e76a894a0f23fc64ac48b24dbaf1c5bf95365b09f8e426fbae");
}

TEST_F(DriveLink, AutoFlagTravelsWithTheCommandThroughTheMailbox) {
    ASSERT_EQ(deliver(make(Type::Hello, 0, 1)), Received::Welcome);
    channel.take();
    auto cmd = make(Type::Cmd, kSession, 2);
    cmd.payload()[12] = 1;
    cmd.seal(key, Type::Cmd, kSession, 2);
    EXPECT_EQ(cmd.bytes[4], 2);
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

TEST_F(DriveLink, NonzeroReservedCommandBitsRevokeTheOwnerLease) {
    ASSERT_EQ(deliver(make(Type::Hello, 0, 1)), Received::Welcome);
    channel.take();
    uint32_t seq = 1;
    for (unsigned offset = 12; offset < 16; ++offset) {
        auto cmd = make(Type::Cmd, kSession, ++seq);
        cmd.payload()[offset] = offset == 12 ? 2 : 1;
        cmd.seal(key, Type::Cmd, kSession, seq);
        EXPECT_EQ(deliver(cmd), Received::InvalidCommand);
        EXPECT_TRUE(channel.take().invalid);
        EXPECT_EQ(session.latest_command().seq, 0u);
    }
}

TEST_F(DriveLink, StateAutoBitMirrorsTheActualLeaseAndClearsForStaleOrReplacedState) {
    RemoteLease lease;
    ASSERT_EQ(deliver(make(Type::Hello, 0, 1)), Received::Welcome);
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
    ASSERT_EQ(deliver(make(Type::Hello, 0, 1)), Received::Welcome);
    ASSERT_TRUE(session.state(snapshot, 1234, reply));
    EXPECT_EQ(reply.payload()[12], 0);
    lease.disarm(RemoteReason::Ps4EStop);
    snapshot.remote = lease.status();
    snapshot.remote.session = session.id();
    ASSERT_TRUE(session.state(snapshot, 1234, reply));
    EXPECT_EQ(reply.payload()[12], 0);
    EXPECT_EQ(reply.payload()[13], 10);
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
    ASSERT_EQ(deliver(make(Type::Hello, 0, 1)), Received::Welcome);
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

TEST_F(DriveLink, NewHelloReplacesPeerAndClearsMailboxAndSequences) {
    const auto hello = make(Type::Hello, 0, 1);
    ASSERT_EQ(deliver(hello), Received::Welcome);
    ASSERT_EQ(deliver(make(Type::Cmd, kSession, 42)), Received::Command);
    const Peer other{kPeer.ip + 1, kPeer.port + 1};
    ASSERT_EQ(deliver(hello, other), Received::Welcome);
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

TEST_F(DriveLink, StateMatchesAuthenticatedWireBytesAndClearsStaleFlags) {
    ASSERT_EQ(deliver(make(Type::Hello, 0, 1)), Received::Welcome);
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
        "4f5243440206000044332211020000002c000000ddccbbaa010203040700000006020600"
        "0000803f000000c00000003f000080be0000003e000080bf01000100"
        "d310e1dc5f6665e58683076ea7399a2d0d6d36c0009b34133eaa66c454590ee5");
    snapshot.ps4_active = false;
    ASSERT_TRUE(session.state(snapshot, 1240, reply));
    EXPECT_EQ(reply.payload()[12], 2u);
    snapshot.stale = true;
    ASSERT_TRUE(session.state(snapshot, 1240, reply));
    EXPECT_EQ(reply.payload()[12], 0u);
}

TEST_F(DriveLink, AuthenticatedEventsReachTheLeaseInControlCycleOrder) {
    RemoteLease lease;
    auto cycle = [&] { lease.update(channel.take(), 1234, true, false, 0); };
    ASSERT_EQ(deliver(make(Type::Hello, 0, 1)), Received::Welcome);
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
    ASSERT_EQ(deliver(make(Type::Hello, 0, 1)), Received::Welcome);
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
    ASSERT_EQ(deliver(make(Type::Hello, 0, 1)), Received::Welcome);
    snapshot.stale = false;
    ASSERT_TRUE(session.state(snapshot, 100001, reply));
    EXPECT_EQ(reply.payload()[12], 0);
    EXPECT_EQ(reply.payload()[13], 7);
    EXPECT_EQ(read_u16(reply.payload() + 14), 0xffff);
}

TEST_F(DriveLink, InvalidOwnerCommandRevokesWithoutAdvancingLastValidCmd) {
    ASSERT_EQ(deliver(make(Type::Hello, 0, 1)), Received::Welcome);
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
