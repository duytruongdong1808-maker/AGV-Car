#pragma once

#include "app/telemetry.h"
#include "protocol.h"
#include "lidar/proximity_guard.h"
#include "teleop/remote_mailbox.h"

namespace drive_link {

struct Peer {
    uint32_t ip;
    uint16_t port;
};

struct Command {
    Type type{};
    uint32_t session = 0;
    uint32_t seq = 0;
    uint64_t received_ms = 0;
    TwistCmd twist{};
    bool auto_mode = false;
    bool odom_required = false;
};

struct Counters {
    uint32_t malformed = 0;
    uint32_t wrong_session_or_peer = 0;
    uint16_t bad_tag = 0;
    uint16_t replay = 0;
    uint32_t accepted_commands = 0;  // CMD, ARM, STOP and source selection
};

enum class Received {
    Dropped, Challenge, Welcome, Command, InvalidCommand, BufferStatusRequested
};

class Session {
public:
    using RandomId = uint32_t (*)();
    using RandomNonce = void (*)(uint8_t* out, size_t size);

    Session(const char* secret, uint32_t boot_id, RandomId random, RandomNonce nonce)
        : key_(secret), random_(random), nonce_(nonce), boot_id_(boot_id) {}

    uint32_t id() const { return id_; }
    Peer peer() const { return peer_; }
    const Counters& counters() const { return counters_; }
    // Owned by the Wi-Fi task. Copied to the control channel after acceptance.
    const Command& latest_command() const { return latest_; }

    void disconnect() {
        id_ = 0;
        peer_ = {};
        latest_ = {};
        last_cmd_seq_ = 0;
        challenge_ = {};
    }

    template <typename Lock>
    Received receive(const uint8_t* data, size_t size, Peer source, uint64_t now_ms,
                     Datagram& reply, RemoteMailbox<Lock>& channel) {
        const PacketStatus status = authenticate(key_, data, size);
        if (status == PacketStatus::BadTag) {
            if (counters_.bad_tag != UINT16_MAX) ++counters_.bad_tag;
            return Received::Dropped;
        }
        if (status == PacketStatus::Malformed) {
            // Only a signed, identifiable CMD from the current owner can
            // revoke authority. Never inspect a missing header or tag.
            if (size >= kHeaderSize + kTagSize && size <= kMaxDatagram &&
                std::memcmp(data, "ORCD", 4) == 0 && data[4] == kVersion &&
                data[5] == static_cast<uint8_t>(Type::Cmd) && id_ &&
                read_u32(data + 8) == id_ && source.ip == peer_.ip && source.port == peer_.port &&
                read_u32(data + 12) > rx_seq_ &&
                key_.verify(data, size - kTagSize, data + size - kTagSize)) {
                rx_seq_ = read_u32(data + 12);
                ++counters_.malformed;
                channel.invalid_command();
                return Received::InvalidCommand;
            }
            return malformed();
        }

        const Type type = static_cast<Type>(data[5]);
        const uint32_t session = read_u32(data + 8);
        const uint32_t seq = read_u32(data + 12);
        const uint8_t* payload = data + kHeaderSize;
        if (type == Type::Hello) {
            if (session != 0 || seq != 1) return malformed();
            // A HELLO never touches the current session, so a captured one
            // replayed later only earns a challenge nobody can answer.
            challenge_ = {true, source, now_ms};
            std::memcpy(challenge_.client, payload, kNonceSize);
            nonce_(challenge_.robot, kNonceSize);
            std::memcpy(reply.payload(), challenge_.client, kNonceSize);
            std::memcpy(reply.payload() + kNonceSize, challenge_.robot, kNonceSize);
            reply.seal(key_, Type::Challenge, 0, 1);
            return Received::Challenge;
        }
        if (type == Type::Join) {
            if (session != 0 || seq != 1) return malformed();
            if (!challenge_.pending || source.ip != challenge_.peer.ip ||
                source.port != challenge_.peer.port || now_ms < challenge_.issued_ms ||
                now_ms - challenge_.issued_ms > kChallengeMs ||
                std::memcmp(payload, challenge_.client, kNonceSize) != 0 ||
                std::memcmp(payload + kNonceSize, challenge_.robot, kNonceSize) != 0) {
                if (counters_.replay != UINT16_MAX) ++counters_.replay;
                return Received::Dropped;
            }
            uint32_t next;
            do { next = random_(); } while (next == 0 || next == id_);
            disconnect();  // Also spends the challenge.
            id_ = next;
            peer_ = source;
            channel.replace_session(id_);
            rx_seq_ = tx_seq_ = 1;
            uint8_t* welcome = reply.payload();
            std::memcpy(welcome, payload, kNonceSize);
            put_u32(welcome + 16, boot_id_);
            put_float(welcome + 20, orc_profile::kRemoteMaxLinearMps);
            put_float(welcome + 24, orc_profile::kRemoteMaxYawRadps);
            put_u16(welcome + 28, orc_profile::kRemoteLeaseStopMs);
            put_u16(welcome + 30, orc_profile::kRemoteLeaseDisarmMs);
            reply.seal(key_, Type::Welcome, id_, tx_seq_);
            return Received::Welcome;
        }

        if (type != Type::Cmd && type != Type::Arm && type != Type::Stop &&
            type != Type::SetSource && type != Type::GetBuffer &&
            type != Type::SetBuffer) return malformed();
        if (id_ == 0 || session != id_ || source.ip != peer_.ip || source.port != peer_.port) {
            ++counters_.wrong_session_or_peer;
            return Received::Dropped;
        }
        if (seq <= rx_seq_) {
            if (counters_.replay != UINT16_MAX) ++counters_.replay;
            return Received::Dropped;
        }
        if (type == Type::GetBuffer) {
            rx_seq_ = seq;
            return Received::BufferStatusRequested;
        }
        if (type == Type::SetBuffer) {
            rx_seq_ = seq;
            if (payload[0] > 1 || payload[1] > proximity::ExtraBuffer::kMaxCm)
                return malformed();
            channel.set_buffer(id_, now_ms, payload[0] != 0, payload[1]);
            return Received::Command;
        }
        Command command{type, id_, seq, now_ms, {}};
        if (type == Type::Cmd) {
            command.twist = {read_float(payload), read_float(payload + 4), read_float(payload + 8)};
            // Flags byte: bit 0 Auto, bit 1 odometry required (return home).
            command.auto_mode = (payload[12] & 1) != 0;
            command.odom_required = (payload[12] & 2) != 0;
            if (!twist_is_finite(command.twist) || (payload[12] & ~3u) ||
                payload[13] || payload[14] || payload[15]) {
                rx_seq_ = seq;
                ++counters_.malformed;
                channel.invalid_command();
                return Received::InvalidCommand;
            }
            last_cmd_seq_ = seq;
            last_cmd_ms_ = now_ms;
            channel.command({seq, now_ms, command.twist, command.auto_mode, command.odom_required});
        } else if (type == Type::Arm) {
            channel.arm(now_ms);
        } else if (type == Type::Stop) {
            channel.stop();
        } else {
            if (payload[0] > static_cast<uint8_t>(ControlSource::Ps4)) {
                rx_seq_ = seq;
                ++counters_.malformed;
                channel.invalid_command();
                return Received::InvalidCommand;
            }
            channel.set_source(static_cast<ControlSource>(payload[0]));
        }
        latest_ = command;
        rx_seq_ = seq;
        ++counters_.accepted_commands;
        return Received::Command;
    }

    bool buffer_state(const TelemetrySnapshot& snapshot, Datagram& packet) {
        if (!id_ || snapshot.stale || tx_seq_ == UINT32_MAX) return false;
        auto* p = packet.payload();
        p[0] = snapshot.extra_buffer_enabled ? 1 : 0;
        p[1] = snapshot.extra_buffer_cm;
        packet.seal(key_, Type::BufferState, id_, ++tx_seq_);
        return true;
    }

    bool state(const TelemetrySnapshot& snapshot, uint64_t now_ms, Datagram& packet) {
        if (id_ == 0) return false;
        if (tx_seq_ == UINT32_MAX) {
            disconnect();
            return false;
        }
        uint8_t* p = packet.payload();
        put_u32(p, boot_id_);
        put_u32(p + 4, snapshot.captured_at_us);
        put_u32(p + 8, last_cmd_seq_);
        const bool odom_valid = !snapshot.stale && snapshot.odometry.valid;
        const auto& remote = snapshot.remote;
        const bool current = remote.session == id_;
        const bool live = current && !snapshot.stale;
        p[12] = (live && remote.armed ? 1 : 0) | (odom_valid ? 2 : 0) |
                (!snapshot.stale && snapshot.ps4_active ? 4 : 0) |
                (live && remote.motion_enabled ? 8 : 0) |
                (live && remote.auto_locked ? 16 : 0) |
                (remote.selected_source == ControlSource::Ps4 ? 32 : 0) |
                (!snapshot.stale && snapshot.ps4_receiver_ready ? 64 : 0) |
                (!snapshot.stale && snapshot.ps4_connected ? 128 : 0);
        const auto reason = !current ? RemoteReason::SessionReplaced :
                            snapshot.stale ? RemoteReason::Interlock : remote.reason;
        p[13] = static_cast<uint8_t>(reason);
        // Age and sequence describe the same accepted CMD, including while
        // the control snapshot is stale or the next control cycle is pending.
        put_u16(p + 14, last_cmd_seq_ ?
            std::min<uint64_t>(now_ms - last_cmd_ms_, UINT16_MAX - 1) : UINT16_MAX);
        const auto& pose = snapshot.odometry.pose;
        const auto& twist = snapshot.odometry.body_velocity;
        put_float(p + 16, pose.x);
        put_float(p + 20, pose.y);
        put_float(p + 24, pose.theta);
        put_float(p + 28, twist.vx);
        put_float(p + 32, twist.vy);
        put_float(p + 36, twist.wz);
        put_u16(p + 40, counters_.bad_tag);
        put_u16(p + 42, counters_.replay);
        packet.seal(key_, Type::State, id_, ++tx_seq_);
        return true;
    }

private:
    Received malformed() {
        ++counters_.malformed;
        return Received::Dropped;
    }

    HmacSha256 key_;
    RandomId random_;
    RandomNonce nonce_;
    const uint32_t boot_id_;
    uint32_t id_ = 0;
    Peer peer_{};
    uint32_t rx_seq_ = 0, tx_seq_ = 0, last_cmd_seq_ = 0;
    uint64_t last_cmd_ms_ = 0;
    Command latest_{};
    Counters counters_{};
    struct Challenge {
        bool pending = false;
        Peer peer{};
        uint64_t issued_ms = 0;
        uint8_t client[kNonceSize]{};
        uint8_t robot[kNonceSize]{};
    } challenge_{};
};

}  // namespace drive_link
