#include "usb/usb_link_service.h"
#include "usb_link/scheduler.h"

#include <algorithm>
#include <array>
#include <cstring>
#include <deque>
#include <limits>
#include <mutex>
#include <vector>

#include <gtest/gtest.h>

namespace {

constexpr char kSecret[] = "0123456789abcdef0123456789abcdef";
constexpr uint32_t kBootId = 0xA1B2C3D4;

struct FakeStream {
    bool open = false;
    size_t max_read = std::numeric_limits<size_t>::max();
    size_t max_write = std::numeric_limits<size_t>::max();
    std::deque<uint8_t> incoming;
    std::vector<uint8_t> outgoing;

    bool connected() const { return open; }
    size_t read(uint8_t* output, size_t capacity) {
        const size_t count = std::min({capacity, max_read, incoming.size()});
        for (size_t i = 0; i < count; ++i) {
            output[i] = incoming.front();
            incoming.pop_front();
        }
        return count;
    }
    size_t write(const uint8_t* data, size_t size) {
        const size_t count = std::min(size, max_write);
        outgoing.insert(outgoing.end(), data, data + count);
        return count;
    }
    void inject(const uint8_t* data, size_t size) {
        incoming.insert(incoming.end(), data, data + size);
    }
};

struct FakeTelemetry final : ITelemetrySource {
    TelemetrySnapshot snapshot{};
    TelemetrySnapshot read_snapshot(uint32_t now_us) const override {
        auto copy = snapshot;
        copy.captured_at_us = now_us;
        copy.stale = false;
        return copy;
    }
};

const usb_link::Record* find_record(const std::vector<usb_link::Record>& records,
                                    usb_link::Channel channel) {
    for (const auto& record : records)
        if (record.channel == channel) return &record;
    return nullptr;
}

uint32_t random_id() {
    static uint32_t next = 0x10203040;
    next += 0x01010101;
    return next;
}

void random_nonce(uint8_t* out, size_t size) {
    static uint8_t next = 0x30;
    for (size_t i = 0; i < size; ++i) out[i] = next++;
}

drive_link::HmacSha256 transport_hmac() {
    char derived[65]{};
    EXPECT_TRUE(usb_link::derive_usb_key(kSecret, derived));
    return drive_link::HmacSha256(derived);
}

class UsbServiceFixture : public ::testing::Test {
protected:
    using Service = usb_link::UsbLinkService<FakeStream, std::mutex>;

    UsbServiceFixture()
        : transport_key_(transport_hmac()), host_decoder_(&transport_key_),
          service_(stream_, telemetry_, mailbox_, kSecret, kBootId,
                   random_id, random_nonce, "test-build") {}

    std::vector<usb_link::Record> receive_device() {
        std::vector<usb_link::Record> result;
        if (!stream_.outgoing.empty()) {
            host_decoder_.feed(stream_.outgoing.data(), stream_.outgoing.size(),
                [&](const usb_link::Record& record) {
                    if (record.channel == usb_link::Channel::Drive &&
                        record.length >= drive_link::kHeaderSize + drive_link::kTagSize &&
                        record.payload[5] == static_cast<uint8_t>(drive_link::Type::State))
                        std::copy_n(record.payload + record.length - drive_link::kTagSize,
                                    proof_.size(), proof_.begin());
                    result.push_back(record);
                });
            stream_.outgoing.clear();
        }
        return result;
    }

    void flush_device(uint64_t now_ms) {
        for (unsigned i = 0; i < 1200; ++i)
            service_.poll_tx(now_ms, static_cast<uint32_t>(now_ms * 1000));
    }

    void send_inner(const drive_link::Datagram& packet, uint32_t epoch,
                    uint32_t outer_seq, uint8_t flags = 0) {
        usb_link::Record record{};
        record.channel = usb_link::Channel::Drive;
        record.flags = flags;
        record.epoch = epoch;
        record.seq = outer_seq;
        record.length = static_cast<uint16_t>(packet.size);
        std::copy_n(packet.bytes, packet.size, record.payload);
        if (usb_link::needs_state_proof(static_cast<drive_link::Type>(packet.bytes[5]))) {
            std::copy(proof_.begin(), proof_.end(), record.payload + record.length);
            record.length += proof_.size();
        }
        send_record(record);
    }

    void send_record(const usb_link::Record& record) {
        std::array<uint8_t, usb_link::kMaxEncodedFrame> frame{};
        const size_t size = usb_link::encode_record(record, transport_key_,
                                                    frame.data(), frame.size());
        EXPECT_GT(size, 0u);
        stream_.inject(frame.data(), size);
    }

    drive_link::Datagram hello() {
        drive_link::Datagram packet;
        for (uint8_t i = 0; i < drive_link::kNonceSize; ++i)
            packet.payload()[i] = i;
        packet.seal(inner_key_, drive_link::Type::Hello, 0, 1);
        return packet;
    }

    drive_link::Datagram join(const drive_link::Datagram& challenge) {
        drive_link::Datagram packet;
        std::memcpy(packet.payload(), challenge.payload(), 2 * drive_link::kNonceSize);
        packet.seal(inner_key_, drive_link::Type::Join, 0, 1);
        return packet;
    }

    ::testing::AssertionResult connect_host(bool observe_only = false) {
        stream_.open = true;
        service_.poll_rx(1);
        flush_device(1);
        auto records = receive_device();
        const auto* caps = find_record(records, usb_link::Channel::BootCaps);
        if (!caps || !caps->authenticated)
            return ::testing::AssertionFailure() << "missing signed BOOT_CAPS";
        epoch_ = caps->epoch;

        const uint8_t mode_flags = observe_only ? 1 : 0;
        send_inner(hello(), epoch_, 1, mode_flags);
        service_.poll_rx(2);
        flush_device(2);
        records = receive_device();
        const auto* challenge_record = find_record(records, usb_link::Channel::Drive);
        if (!challenge_record || challenge_record->payload[5] !=
            static_cast<uint8_t>(drive_link::Type::Challenge))
            return ::testing::AssertionFailure() << "missing authenticated challenge";
        drive_link::Datagram challenge;
        challenge.size = challenge_record->length;
        std::copy_n(challenge_record->payload, challenge_record->length, challenge.bytes);

        send_inner(join(challenge), epoch_, 2, mode_flags);
        for (unsigned i = 0; i < 4; ++i) service_.poll_rx(3);
        flush_device(3);
        records = receive_device();
        const auto* welcome_record = find_record(records, usb_link::Channel::Drive);
        if (!welcome_record || welcome_record->payload[5] !=
            static_cast<uint8_t>(drive_link::Type::Welcome))
            return ::testing::AssertionFailure() << "missing authenticated welcome";
        session_id_ = drive_link::read_u32(welcome_record->payload + 8);
        if (service_.drive_session() != session_id_)
            return ::testing::AssertionFailure() << "session snapshot differs from Welcome";
        return ::testing::AssertionSuccess();
    }

    FakeStream stream_;
    FakeTelemetry telemetry_;
    RemoteMailbox<std::mutex> mailbox_;
    drive_link::HmacSha256 inner_key_{kSecret};
    drive_link::HmacSha256 transport_key_;
    usb_link::Decoder host_decoder_;
    Service service_;
    std::array<uint8_t, usb_link::kStateProofSize> proof_{};
    uint32_t epoch_ = 0;
    uint32_t session_id_ = 0;
};

TEST_F(UsbServiceFixture, ObserveOnlyBlocksArmCommandAndSourceButPreservesStop) {
    ASSERT_TRUE(connect_host(true));
    const RemoteInput barrier = mailbox_.take();
    ASSERT_TRUE(barrier.replaced);

    drive_link::Datagram command;
    drive_link::put_float(command.payload(), 0.2f);
    drive_link::put_float(command.payload() + 4, 0.0f);
    drive_link::put_float(command.payload() + 8, 0.0f);
    command.seal(inner_key_, drive_link::Type::Cmd, session_id_, 2);
    drive_link::Datagram arm;
    arm.seal(inner_key_, drive_link::Type::Arm, session_id_, 3);
    drive_link::Datagram source;
    source.payload()[0] = 1;
    source.seal(inner_key_, drive_link::Type::SetSource, session_id_, 4);
    send_inner(command, epoch_, 3, 1);
    send_inner(arm, epoch_, 4, 1);
    send_inner(source, epoch_, 5, 1);
    for (unsigned i = 0; i < 3; ++i) service_.poll_rx(4);

    const RemoteInput denied = mailbox_.take();
    EXPECT_TRUE(denied.stop);
    EXPECT_FALSE(denied.arm);
    EXPECT_EQ(denied.latest.seq, 0u);

    drive_link::Datagram stop;
    stop.seal(inner_key_, drive_link::Type::Stop, session_id_, 5);
    send_inner(stop, epoch_, 6, 1);
    service_.poll_rx(5);
    EXPECT_TRUE(mailbox_.take().stop);
}

TEST_F(UsbServiceFixture, ObserveOnlyAuthorityCannotChangeWithinTransportEpoch) {
    ASSERT_TRUE(connect_host(true));
    ASSERT_NE(service_.drive_session(), 0u);
    drive_link::Datagram arm;
    arm.seal(inner_key_, drive_link::Type::Arm, session_id_, 2);
    send_inner(arm, epoch_, 3, 0);  // A mode change is a session fault.
    service_.poll_rx(4);

    EXPECT_EQ(service_.drive_session(), 0u);
    const RemoteInput revoked = mailbox_.take();
    EXPECT_TRUE(revoked.stop);
    EXPECT_TRUE(revoked.replaced);
}

TEST(UsbNoWifiColdBoot, MissingDriveSecretHasOnlyDisplayDiscovery) {
    FakeStream stream;
    FakeTelemetry telemetry;
    RemoteMailbox<std::mutex> mailbox;
    usb_link::UsbLinkService<FakeStream, std::mutex> service(
        stream, telemetry, mailbox, "", kBootId, random_id, random_nonce, "test-build");
    usb_link::Decoder host(nullptr);
    stream.open = true;
    service.poll_rx(1);
    service.poll_tx(1, 1000);

    std::vector<usb_link::Record> records;
    host.feed(stream.outgoing.data(), stream.outgoing.size(),
              [&](const usb_link::Record& record) { records.push_back(record); });
    ASSERT_EQ(records.size(), 1u);
    EXPECT_FALSE(records[0].authenticated);
    EXPECT_EQ(records[0].channel, usb_link::Channel::BootCaps);
    EXPECT_EQ(records[0].epoch, 0u);
    EXPECT_EQ(records[0].seq, 0u);
}

TEST_F(UsbServiceFixture, StateContinuesWithLidarStopped) {
    ASSERT_TRUE(connect_host());
    const auto join_input = mailbox_.take();
    ASSERT_TRUE(join_input.replaced);
    EXPECT_EQ(join_input.session, session_id_);

    service_.poll_tx(53, 53000);
    flush_device(53);
    const auto records = receive_device();
    const auto* state = find_record(records, usb_link::Channel::Drive);
    const auto* hardware = find_record(records, usb_link::Channel::Hardware);
    ASSERT_NE(state, nullptr);
    EXPECT_EQ(hardware, nullptr);  // Hardware has an independent 200 ms period.
    EXPECT_EQ(state->payload[5], static_cast<uint8_t>(drive_link::Type::State));
    EXPECT_EQ(drive_link::read_u32(state->payload + 8), session_id_);
}

TEST_F(UsbServiceFixture, HardwareTelemetryDoesNotWaitForDriveHandshake) {
    stream_.open = true;
    service_.poll_rx(1);
    flush_device(51);
    const auto records = receive_device();
    ASSERT_EQ(records.size(), 2u);
    EXPECT_EQ(records[0].channel, usb_link::Channel::BootCaps);
    EXPECT_EQ(records[1].channel, usb_link::Channel::Hardware);
    EXPECT_EQ(records[1].length, usb_link::kHardwarePayloadSize);
}

TEST_F(UsbServiceFixture, LateCommandCannotRenewTheRemoteMailbox) {
    ASSERT_TRUE(connect_host());
    ASSERT_TRUE(mailbox_.take().replaced);

    drive_link::Datagram command;
    drive_link::put_float(command.payload(), 0.2f);
    drive_link::put_float(command.payload() + 4, 0.0f);
    drive_link::put_float(command.payload() + 8, 0.0f);
    command.seal(inner_key_, drive_link::Type::Cmd, session_id_, 2);
    send_inner(command, epoch_, 3);
    for (unsigned i = 0; i < 2; ++i) service_.poll_rx(4);
    const RemoteInput accepted = mailbox_.take();
    ASSERT_EQ(accepted.latest.seq, 2u);

    send_inner(command, epoch_, 4);
    service_.poll_rx(1000);
    const RemoteInput replayed = mailbox_.take();
    EXPECT_EQ(replayed.latest.seq, 0u);
    EXPECT_FALSE(replayed.arm);
    EXPECT_FALSE(replayed.invalid);
}

TEST(UsbScheduler, ScanBackpressureDoesNotStarveState) {
    usb_link::TxScheduler scheduler;
    usb_link::Record scan{};
    scan.channel = usb_link::Channel::Scan; scan.epoch = 1; scan.seq = 1;
    scan.length = 1; scan.payload[0] = 1;
    usb_link::Record hardware{};
    hardware.channel = usb_link::Channel::Hardware; hardware.epoch = 1; hardware.seq = 2;
    hardware.length = 1; hardware.payload[0] = 2;
    usb_link::Record state{};
    state.channel = usb_link::Channel::Drive; state.epoch = 1; state.seq = 3;
    state.length = 1; state.payload[0] = 3;
    usb_link::Record newer_scan{};
    newer_scan.channel = usb_link::Channel::Scan; newer_scan.epoch = 1; newer_scan.seq = 4;
    newer_scan.length = 1; newer_scan.payload[0] = 4;
    scheduler.replace_latest(scan);
    scheduler.replace_latest(hardware);
    scheduler.replace_latest(state);
    scheduler.replace_latest(newer_scan);
    ASSERT_EQ(scheduler.pending_count(), 3u);

    usb_link::Record next;
    ASSERT_TRUE(scheduler.take_next(next));
    EXPECT_EQ(next.channel, usb_link::Channel::Drive);
    EXPECT_EQ(next.seq, 3u);
    ASSERT_TRUE(scheduler.take_next(next));
    EXPECT_EQ(next.channel, usb_link::Channel::Hardware);
    ASSERT_TRUE(scheduler.take_next(next));
    EXPECT_EQ(next.channel, usb_link::Channel::Scan);
    EXPECT_EQ(next.seq, 4u);
}

TEST(UsbPayloads, HardwareIsFixedSnapshotAndScanFragmentsRetainAcquisitionTime) {
    TelemetrySnapshot snapshot{};
    snapshot.captured_at_us = 0x12345678;
    snapshot.state = RuntimeState::kDriving;
    snapshot.fault = RuntimeFault::kImuUnavailable;
    snapshot.stop_reason = StopReason::kAgentDisconnected;
    snapshot.battery_v = 12.5f;
    snapshot.motor_duty[0] = 1.5f;
    snapshot.motor_duty[1] = -0.25f;
    snapshot.teleop.twist = {0.1f, -0.2f, 0.3f};
    snapshot.odometry.body_velocity = {0.4f, 0.5f, -0.6f};
    snapshot.odometry.valid = true;
    snapshot.remote.armed = true;
    snapshot.remote.auto_locked = true;
    snapshot.control_deadline_ok = true;

    uint8_t hardware[usb_link::kHardwarePayloadSize]{};
    ASSERT_EQ(usb_link::serialize_hardware(snapshot, hardware), sizeof(hardware));
    EXPECT_EQ(hardware[0], 2u);
    EXPECT_EQ(hardware[1], static_cast<uint8_t>(RuntimeState::kDriving));
    EXPECT_EQ(usb_link::read_u32(hardware + 4), snapshot.captured_at_us);
    EXPECT_EQ(usb_link::read_u16(hardware + 10), 12500u);
    EXPECT_EQ(usb_link::read_u16(hardware + 14), 1000u);
    EXPECT_EQ(static_cast<int16_t>(usb_link::read_u16(hardware + 16)), -250);
    EXPECT_EQ(hardware[46], static_cast<uint8_t>(StopReason::kAgentDisconnected));

    struct ScanFixture { RosScan::Frame scan; uint32_t boot_id; };
    ScanFixture scan{};
    scan.boot_id = 0xAABBCCDD;
    scan.scan.seq = 0x11223344;
    scan.scan.start_us = 0x01020304;
    scan.scan.end_us = 0x05060708;
    scan.scan.scan_time_us = 200000;
    scan.scan.ranges_mm[359] = 1234;
    scan.scan.quality[17] = 55;

    usb_link::ScanFragmenter fragmenter;
    ASSERT_TRUE(fragmenter.begin(scan));
    ASSERT_EQ(usb_link::kMaxSerializedScanFragments, 3u);
    uint8_t fragment[usb_link::kMaxPayload]{};
    const size_t first = fragmenter.next(fragment);
    EXPECT_EQ(first, usb_link::kMaxPayload);
    EXPECT_EQ(usb_link::read_u32(fragment), scan.boot_id);
    EXPECT_EQ(usb_link::read_u32(fragment + 4), scan.scan.seq);
    EXPECT_EQ(usb_link::read_u32(fragment + 8), scan.scan.start_us);
    EXPECT_EQ(usb_link::read_u32(fragment + 12), scan.scan.end_us);
    EXPECT_EQ(usb_link::read_u16(fragment + 16), 0u);
    EXPECT_EQ(usb_link::read_u16(fragment + 18), 3u);
    EXPECT_EQ(fragment[usb_link::kScanFragmentHeaderSize], 1u);
    const size_t second = fragmenter.next(fragment);
    const size_t third = fragmenter.next(fragment);
    EXPECT_EQ(second, usb_link::kMaxPayload);
    EXPECT_EQ(third, usb_link::kScanFragmentHeaderSize +
                     (usb_link::kSerializedScanSize - 2 * usb_link::kScanFragmentDataSize));
    EXPECT_FALSE(fragmenter.active());
    EXPECT_EQ(fragmenter.next(fragment), 0u);
}

TEST(UsbPayloads, AbandoningAScanPreventsAnyRemainingFragments) {
    struct ScanFixture { RosScan::Frame scan; uint32_t boot_id; } scan{};
    scan.boot_id = 5;
    scan.scan.seq = 9;
    scan.scan.start_us = 10;
    scan.scan.end_us = 20;
    usb_link::ScanFragmenter fragmenter;
    ASSERT_TRUE(fragmenter.begin(scan));
    uint8_t fragment[usb_link::kMaxPayload]{};
    ASSERT_GT(fragmenter.next(fragment), 0u);
    fragmenter.reset();
    EXPECT_FALSE(fragmenter.active());
    EXPECT_EQ(fragmenter.next(fragment), 0u);
}

TEST_F(UsbServiceFixture, StopSupersedesPendingArm) {
    ASSERT_TRUE(connect_host());
    RemoteLease lease;
    const RemoteInput barrier = mailbox_.take();
    ASSERT_TRUE(barrier.replaced);
    lease.update(barrier, 3, true, false, 0);

    drive_link::Datagram command;
    drive_link::put_float(command.payload(), 0.0f);
    drive_link::put_float(command.payload() + 4, 0.0f);
    drive_link::put_float(command.payload() + 8, 0.0f);
    command.seal(inner_key_, drive_link::Type::Cmd, session_id_, 2);
    drive_link::Datagram arm;
    arm.seal(inner_key_, drive_link::Type::Arm, session_id_, 3);
    drive_link::Datagram stop;
    stop.seal(inner_key_, drive_link::Type::Stop, session_id_, 4);
    send_inner(command, epoch_, 3);
    send_inner(arm, epoch_, 4);
    send_inner(stop, epoch_, 5);
    for (unsigned i = 0; i < 4; ++i) service_.poll_rx(4);

    RemoteInput pending = mailbox_.take();
    ASSERT_TRUE(pending.arm);
    ASSERT_TRUE(pending.stop);
    lease.update(pending, 5, true, false, 0);
    EXPECT_FALSE(lease.status().armed);
    EXPECT_FALSE(lease.status().motion_enabled);
}

TEST_F(UsbServiceFixture, DisconnectWhileArmedRevokesAndOldEpochCannotRenew) {
    ASSERT_TRUE(connect_host());
    RemoteLease lease;
    const RemoteInput barrier = mailbox_.take();
    ASSERT_TRUE(barrier.replaced);
    lease.update(barrier, 3, true, false, 0);

    drive_link::Datagram command;
    drive_link::put_float(command.payload(), 0.0f);
    drive_link::put_float(command.payload() + 4, 0.0f);
    drive_link::put_float(command.payload() + 8, 0.0f);
    command.seal(inner_key_, drive_link::Type::Cmd, session_id_, 2);
    drive_link::Datagram arm;
    arm.seal(inner_key_, drive_link::Type::Arm, session_id_, 3);
    send_inner(command, epoch_, 3);
    send_inner(arm, epoch_, 4);
    for (unsigned i = 0; i < 4; ++i) service_.poll_rx(4);

    RemoteInput armed = mailbox_.take();
    lease.update(armed, 5, true, false, 0);
    ASSERT_TRUE(lease.status().armed);

    const uint32_t old_epoch = epoch_;
    drive_link::Datagram late;
    drive_link::put_float(late.payload(), 0.2f);
    drive_link::put_float(late.payload() + 4, 0.0f);
    drive_link::put_float(late.payload() + 8, 0.0f);
    late.seal(inner_key_, drive_link::Type::Cmd, session_id_, 4);
    send_inner(late, old_epoch, 5);
    std::vector<uint8_t> old_frame(stream_.incoming.begin(), stream_.incoming.end());
    stream_.incoming.clear();

    stream_.open = false;
    service_.poll_rx(10);
    RemoteInput revoked = mailbox_.take();
    ASSERT_TRUE(revoked.stop);
    ASSERT_TRUE(revoked.replaced);
    lease.update(revoked, 11, true, false, 0);
    EXPECT_FALSE(lease.status().armed);

    stream_.open = true;
    service_.poll_rx(12);
    flush_device(12);
    ASSERT_NE(service_.epoch(), old_epoch);
    stream_.inject(old_frame.data(), old_frame.size());
    service_.poll_rx(13);
    const RemoteInput after_replay = mailbox_.take();
    EXPECT_EQ(after_replay.latest.seq, 0u);
    EXPECT_FALSE(after_replay.arm);
}

TEST_F(UsbServiceFixture, ShortWritesResumeTheSameFrameWithoutRestartingIt) {
    stream_.open = true;
    stream_.max_write = 3;
    service_.poll_rx(1);
    for (unsigned i = 0; i < 400; ++i) service_.poll_tx(1, 1000);

    const auto records = receive_device();
    const auto* caps = find_record(records, usb_link::Channel::BootCaps);
    const auto* hardware = find_record(records, usb_link::Channel::Hardware);
    ASSERT_NE(caps, nullptr);
    ASSERT_NE(hardware, nullptr);
    EXPECT_TRUE(caps->authenticated);
    EXPECT_NE(caps->epoch, 0u);
}

TEST_F(UsbServiceFixture, AuthenticatedFreshnessExpiresAndClearsOnDisconnect) {
    ASSERT_TRUE(connect_host());
    EXPECT_TRUE(service_.transport_connected());
    EXPECT_EQ(service_.transport_epoch(), epoch_);
    EXPECT_EQ(service_.drive_session(), session_id_);
    EXPECT_FALSE(service_.authenticated_recent(3, 50));  // JOIN is not LiDAR liveness.

    stream_.open = false;
    service_.poll_rx(4);
    EXPECT_FALSE(service_.transport_connected());
    EXPECT_EQ(service_.transport_epoch(), 0u);
    EXPECT_EQ(service_.drive_session(), 0u);
    EXPECT_FALSE(service_.authenticated_recent(4, 1000));

    stream_.open = true;
    service_.poll_rx(5);
    flush_device(5);
    EXPECT_TRUE(service_.transport_connected());
    EXPECT_NE(service_.transport_epoch(), epoch_);
}

TEST_F(UsbServiceFixture, FullUsbScanAndStateFitTheRealTxBudget) {
    ASSERT_TRUE(connect_host());
    stream_.max_write = 64;
    using usb_link::Channel;
    struct ScanFixture { RosScan::Frame scan; uint32_t boot_id; } frame{};
    frame.boot_id = 5;
    usb_link::ScanFragmenter fragments;
    const uint8_t lidar_status[26]{};
    int scans = 0, states = 0, hardware = 0;
    for (unsigned t = 5; t < 60005; t += 5) {
        if ((t - 5) % 50 == 0)
            service_.enqueue_latest(Channel::LidarStatus, lidar_status, sizeof(lidar_status));
        if ((t - 5) % 200 == 0) {
            service_.discard_latest(Channel::Scan);
            fragments.reset();
            frame.scan.seq++;
            ASSERT_TRUE(fragments.begin(frame));
        }
        if (fragments.active() && service_.can_schedule(Channel::Scan)) {
            uint8_t data[usb_link::kMaxPayload]{};
            const auto len = fragments.next(data);
            ASSERT_TRUE(service_.enqueue_latest(Channel::Scan, data, len));
        }
        service_.poll_tx(t, t * 1000);
        for (const auto& rec : receive_device()) {
            if (rec.channel == Channel::Drive) ++states;
            if (rec.channel == Channel::Hardware) ++hardware;
            if (rec.channel == Channel::Scan && usb_link::read_u16(rec.payload + 16) == 2) ++scans;
        }
    }
    EXPECT_GE(scans, 295) << "60s complete scans=" << scans << " STATE=" << states << " HW=" << hardware;
    EXPECT_GE(states, 1170);
    EXPECT_GE(hardware, 295);
}

TEST_F(UsbServiceFixture, DelayedCommandSameEpochDoesNotReachMailbox) {
    ASSERT_TRUE(connect_host());
    mailbox_.take();
    drive_link::Datagram packet;
    std::memset(packet.payload(), 0, 16);
    packet.seal(inner_key_, drive_link::Type::Cmd, session_id_, 2);
    send_inner(packet, epoch_, 3);
    for (unsigned i = 0; i < 2; ++i) service_.poll_rx(1500);
    EXPECT_EQ(mailbox_.take().latest.seq, 0u);
    drive_link::Datagram stop;
    stop.seal(inner_key_, drive_link::Type::Stop, session_id_, 3);
    send_inner(stop, epoch_, 4);
    service_.poll_rx(1501);
    EXPECT_TRUE(mailbox_.take().stop);
}

TEST_F(UsbServiceFixture, ObserveHeartbeatMaintainsLidarWithoutRenewingDriveLease) {
    ASSERT_TRUE(connect_host(true));
    mailbox_.take();
    usb_link::Record heartbeat{};
    heartbeat.flags = usb_link::kHostFlagObserveOnly;
    heartbeat.channel = usb_link::Channel::LidarHeartbeat;
    heartbeat.epoch = epoch_;
    heartbeat.seq = 3;
    heartbeat.length = proof_.size();
    std::copy(proof_.begin(), proof_.end(), heartbeat.payload);
    send_record(heartbeat);
    service_.poll_rx(75);
    EXPECT_TRUE(service_.authenticated_recent(75, 50));
    EXPECT_EQ(mailbox_.take().latest.seq, 0u);
    flush_device(75);
    const auto reply = receive_device();
    const auto* ack = find_record(reply, usb_link::Channel::LidarHeartbeat);
    ASSERT_NE(ack, nullptr);
    EXPECT_EQ(usb_link::read_u32(ack->payload + usb_link::kStateProofSize), 75000u);

    ++heartbeat.seq;
    send_record(heartbeat);
    service_.poll_rx(500);
    EXPECT_FALSE(service_.authenticated_recent(500, 50));
    EXPECT_EQ(mailbox_.take().latest.seq, 0u);
}

}  // namespace
