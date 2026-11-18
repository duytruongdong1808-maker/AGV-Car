#pragma once

#include "app/telemetry.h"
#include "protocol.h"

namespace drive_link {

struct Peer {
    uint32_t ip;
    uint16_t port;
};

struct Command {
    Type type{};
    uint32_t session = 0;
    uint32_t seq = 0;
    uint32_t received_ms = 0;
    TwistCmd twist{};
};

struct Counters {
    uint32_t malformed = 0;
    uint32_t wrong_session_or_peer = 0;
    uint16_t bad_tag = 0;
    uint16_t replay = 0;
    uint32_t accepted_commands = 0;  // CMD, ARM and STOP
};

enum class Received { Dropped, Welcome, Command };

class Session {
public:
    using RandomId = uint32_t (*)();

    Session(const char* secret, uint32_t boot_id, RandomId random)
        : key_(secret), random_(random), boot_id_(boot_id) {}

    uint32_t id() const { return id_; }
    Peer peer() const { return peer_; }
    const Counters& counters() const { return counters_; }
    // F1 mailbox is owned and accessed only by the Wi-Fi task.
    const Command& latest_command() const { return latest_; }

    void disconnect() {
        id_ = 0;
        peer_ = {};
        latest_ = {};
        last_cmd_seq_ = 0;
    }

    Received receive(const uint8_t* data, size_t size, Peer source, uint32_t now_ms,
                     Datagram& welcome) {
        const PacketStatus status = authenticate(key_, data, size);
        if (status == PacketStatus::BadTag) {
            if (counters_.bad_tag != UINT16_MAX) ++counters_.bad_tag;
            return Received::Dropped;
        }
        if (status == PacketStatus::Malformed) return malformed();

        const Type type = static_cast<Type>(data[5]);
        const uint32_t session = read_u32(data + 8);
        const uint32_t seq = read_u32(data + 12);
        const uint8_t* payload = data + kHeaderSize;
        if (type == Type::Hello) {
            if (session != 0 || seq != 1) return malformed();
            uint32_t next;
            do { next = random_(); } while (next == 0 || next == id_);
            disconnect();
            id_ = next;
            peer_ = source;
            rx_seq_ = tx_seq_ = 1;
            uint8_t* reply = welcome.payload();
            std::memcpy(reply, payload, 16);
            put_u32(reply + 16, boot_id_);
            put_float(reply + 20, 0.10f);
            put_float(reply + 24, 0.30f);
            put_u16(reply + 28, 200);
            put_u16(reply + 30, 1000);
            welcome.seal(key_, Type::Welcome, id_, tx_seq_);
            return Received::Welcome;
        }

        if (type != Type::Cmd && type != Type::Arm && type != Type::Stop) return malformed();
        if (id_ == 0 || session != id_ || source.ip != peer_.ip || source.port != peer_.port) {
            ++counters_.wrong_session_or_peer;
            return Received::Dropped;
        }
        if (seq <= rx_seq_) {
            if (counters_.replay != UINT16_MAX) ++counters_.replay;
            return Received::Dropped;
        }
        Command command{type, id_, seq, now_ms, {}};
        if (type == Type::Cmd) {
            command.twist = {read_float(payload), read_float(payload + 4), read_float(payload + 8)};
            last_cmd_seq_ = seq;
        }
        latest_ = command;
        rx_seq_ = seq;
        ++counters_.accepted_commands;
        return Received::Command;
    }

    bool state(const TelemetrySnapshot& snapshot, Datagram& packet) {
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
        const bool ps4_active = !snapshot.stale && snapshot.ps4_connected &&
            (snapshot.teleop.direction != Ps4Direction::kStopped || snapshot.conveyor_percent != 0);
        p[12] = (odom_valid ? 2 : 0) | (ps4_active ? 4 : 0);
        p[13] = 2;  // not_armed
        put_u16(p + 14, UINT16_MAX);  // No lease in F1.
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
    const uint32_t boot_id_;
    uint32_t id_ = 0;
    Peer peer_{};
    uint32_t rx_seq_ = 0, tx_seq_ = 0, last_cmd_seq_ = 0;
    Command latest_{};
    Counters counters_{};
};

}  // namespace drive_link
