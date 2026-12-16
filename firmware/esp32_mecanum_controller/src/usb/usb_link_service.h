#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "app/telemetry.h"
#include "drive_link/session.h"
#include "usb_link/framing.h"
#include "usb_link/payloads.h"
#include "usb_link/scheduler.h"

namespace usb_link {

constexpr uint32_t kCapabilityDriveV4 = 1u << 0;
constexpr uint32_t kCapabilityStateInDrive = 1u << 1;
constexpr uint32_t kCapabilityScan = 1u << 2;
constexpr uint32_t kCapabilityHardware = 1u << 3;
constexpr uint32_t kCapabilityLidarControl = 1u << 4;
constexpr uint32_t kCapabilityStateProof = 1u << 5;
constexpr size_t kStateProofSize = 8;

inline bool needs_state_proof(drive_link::Type type) {
    return type == drive_link::Type::Cmd || type == drive_link::Type::Arm ||
           type == drive_link::Type::SetSource;
}

constexpr uint32_t kStatusDriveKeyPresent = 1u << 0;
constexpr uint32_t kStatusHardwareProfileValid = 1u << 1;
constexpr uint32_t kStatusDiagnosticOnly = 1u << 2;
constexpr uint32_t kStatusDriveCalibrationReady = 1u << 3;

// The stream adapter must only perform bounded nonblocking reads/writes. A
// short write is resumed from its exact byte offset on the next TX poll.
template <typename Stream, typename Lock>
class UsbLinkService {
public:
    using RandomId = drive_link::Session::RandomId;
    using RandomNonce = drive_link::Session::RandomNonce;
    using RecordHandler = void (*)(void*, const Record&, uint32_t);

    UsbLinkService(Stream& stream, const ITelemetrySource& telemetry,
                   RemoteMailbox<Lock>& channel, const char* drive_secret,
                   uint32_t boot_id, RandomId random, RandomNonce nonce,
                   const char* build_id, uint32_t capabilities =
                       kCapabilityDriveV4 | kCapabilityStateInDrive,
                   uint32_t status_flags = 0)
        : stream_(stream), telemetry_(telemetry), channel_(channel),
          drive_secret_(drive_secret ? drive_secret : ""),
          session_(drive_secret_, boot_id, random, nonce),
          random_(random), boot_id_(boot_id), build_id_(build_id ? build_id : ""),
          configured_capabilities_(capabilities | kCapabilityStateProof), configured_status_flags_(status_flags) {
        key_available_ = secret_is_valid(drive_secret_);
        if (key_available_) {
            char derived[65]{};
            key_available_ = derive_usb_key(drive_secret_, derived);
            if (key_available_) {
                transport_key_ = drive_link::HmacSha256(derived);
                decoder_ = Decoder(&transport_key_);
            }
        }
    }

    bool connected() const { return link_up_; }
    bool transport_connected() const {
        return link_up_observed_.load(std::memory_order_acquire);
    }
    uint32_t transport_epoch() const {
        return transport_epoch_observed_.load(std::memory_order_acquire);
    }
    bool has_key() const { return key_available_; }
    uint32_t epoch() const { return epoch_; }
    uint32_t drive_session() const {
        return drive_session_observed_.load(std::memory_order_acquire);
    }
    size_t queued_records() const { return scheduler_.pending_count(); }
    void set_status_flags(uint32_t flags) { configured_status_flags_ = flags; }
    bool authenticated_recent(uint32_t now_ms, uint32_t maximum_age_ms) const {
        return key_available_ && have_authenticated_rx_.load(std::memory_order_acquire) &&
               static_cast<uint32_t>(now_ms -
                   last_authenticated_rx_ms_.load(std::memory_order_relaxed)) <= maximum_age_ms;
    }
    bool can_schedule(Channel channel) const {
        return !scheduler_.pending(channel) &&
               !(current_size_ && current_record_.channel == channel);
    }
    void set_record_handler(void* context, RecordHandler handler) {
        handler_context_ = context;
        record_handler_ = handler;
    }
    bool enqueue_control(Channel channel, const uint8_t* payload, size_t length) {
        return enqueue(channel, payload, length, true);
    }
    bool enqueue_latest(Channel channel, const uint8_t* payload, size_t length) {
        return enqueue(channel, payload, length, false);
    }
    void discard_latest(Channel channel) { scheduler_.discard(channel); }

    void poll_rx(uint32_t now_ms) {
        if (!stream_.connected()) {
            disconnect();
            return;
        }
        if (!link_up_ && !connect()) return;

        uint8_t input[128];
        const size_t count = std::min(stream_.read(input, sizeof(input)), sizeof(input));
        if (count) {
            last_rx_ms_ = now_ms;
            decoder_.feed(input, count, [&](const Record& record) {
                receive_record(record, now_ms);
            });
        }
        if (decoder_.has_partial()) {
            if (!count && static_cast<uint32_t>(now_ms - last_rx_ms_) >= kPartialTimeoutMs) {
                decoder_.discard_partial();
                last_rx_ms_ = now_ms;
            }
        } else {
            last_rx_ms_ = now_ms;
        }
    }

    void poll_tx(uint32_t now_ms, uint32_t now_us) {
        if (!stream_.connected()) {
            disconnect();
            return;
        }
        if (!link_up_ && !connect()) return;

        if (due(now_ms, next_state_ms_)) {
            const uint32_t lateness = now_ms - next_state_ms_;
            next_state_ms_ += (lateness / kStatePeriodMs + 1) * kStatePeriodMs;
            if (session_.id()) {
                const TelemetrySnapshot snapshot = telemetry_.read_snapshot(now_us);
                drive_link::Datagram state;
                const uint32_t old_session = session_.id();
                if (session_.state(snapshot, now_ms, state))
                    queue_drive_state(state);
                else if (old_session && !session_.id())
                    revoke_session();
            }
        }
        if (due(now_ms, next_hardware_ms_)) {
            const uint32_t lateness = now_ms - next_hardware_ms_;
            next_hardware_ms_ += (lateness / kHardwarePeriodMs + 1) * kHardwarePeriodMs;
            uint8_t hardware[kHardwarePayloadSize]{};
            const auto snapshot = telemetry_.read_snapshot(now_us);
            const size_t hardware_size = serialize_hardware(snapshot, hardware);
            enqueue_latest(Channel::Hardware, hardware, hardware_size);
        }
        // Two bounded writes per pass. Re-check priority at each record boundary.
        for (unsigned i = 0; i < 2 && write_next(now_ms, now_us); ++i) {}
    }

private:
    bool write_next(uint32_t now_ms, uint32_t now_us) {
        if (!current_size_) {
            if (!scheduler_.take_next(current_record_)) return false;
            if (current_record_.authenticated) {
                if (!key_available_ || !link_up_ || !outer_tx_seq_ ||
                    outer_tx_seq_ == UINT32_MAX) {
                    disconnect();
                    return false;
                }
                current_record_.epoch = epoch_;
                current_record_.seq = outer_tx_seq_++;
            }
            if (current_record_.channel == Channel::LidarHeartbeat)
                write_u32(current_record_.payload + kStateProofSize, now_us);
            const size_t prefix = sync_pending_ ? 1 : 0;
            if (prefix) current_frame_[0] = 0;
            const size_t encoded_size = encode(
                current_record_, current_frame_.data() + prefix,
                current_frame_.size() - prefix);
            current_size_ = encoded_size ? encoded_size + prefix : 0;
            current_offset_ = 0;
            if (!current_size_) {
                disconnect();
                return false;
            }
            sync_pending_ = false;
            current_started_ms_ = now_ms;
        }

        const size_t remaining = current_size_ - current_offset_;
        const size_t written = stream_.write(current_frame_.data() + current_offset_, remaining);
        if (written > remaining) {
            disconnect();
            return false;
        }
        current_offset_ += written;
        if (current_offset_ == current_size_) {
            remember_state_proof();
            current_offset_ = current_size_ = 0;
        }
        return written != 0;
    }

public:

    void disconnect() {
        if (link_up_ || session_.id()) revoke_session();
        link_up_ = false;
        transport_epoch_observed_.store(0, std::memory_order_release);
        link_up_observed_.store(false, std::memory_order_release);
        decoder_.reset_partial();
        scheduler_.clear();
        current_size_ = current_offset_ = 0;
        last_authenticated_rx_ms_.store(0, std::memory_order_relaxed);
        have_authenticated_rx_.store(false, std::memory_order_release);
        next_state_ms_ = next_hardware_ms_ = 0;
        sync_pending_ = false;
        host_mode_latched_ = false;
        host_mode_flags_ = 0;
        host_mode_fault_ = false;
    }

private:
    static constexpr uint32_t kStatePeriodMs = 50;
    static constexpr uint32_t kHardwarePeriodMs = 200;
    static constexpr uint32_t kPartialTimeoutMs = 100;
    static constexpr drive_link::Peer kLocalPeer{0x555342u, 1};

    static bool due(uint32_t now, uint32_t deadline) {
        return static_cast<int32_t>(now - deadline) >= 0;
    }

    static bool secret_is_valid(const char* secret) {
        if (!secret || std::strlen(secret) < 32) return false;
        for (const auto* byte = reinterpret_cast<const uint8_t*>(secret); *byte; ++byte)
            if (*byte > 0x7f) return false;
        return true;
    }

    bool enqueue(Channel channel, const uint8_t* payload, size_t length, bool control) {
        if (!link_up_ || !key_available_ || !payload || length > kMaxPayload ||
            channel == Channel::BootCaps)
            return false;
        Record record{};
        record.channel = channel;
        record.length = static_cast<uint16_t>(length);
        if (length) std::memcpy(record.payload, payload, length);
        return control ? scheduler_.queue_control(record)
                       : scheduler_.replace_latest(record);
    }

    bool connect() {
        if (!random_) return false;
        uint32_t next_epoch = 0;
        for (unsigned attempt = 0; attempt < 16 && !next_epoch; ++attempt) {
            const uint32_t candidate = random_();
            if (candidate && candidate != previous_epoch_) next_epoch = candidate;
        }
        if (!next_epoch) return false;

        epoch_ = previous_epoch_ = next_epoch;
        transport_epoch_observed_.store(epoch_, std::memory_order_release);
        outer_tx_seq_ = 1;
        link_up_ = true;
        link_up_observed_.store(true, std::memory_order_release);
        host_mode_latched_ = false;
        host_mode_flags_ = 0;
        host_mode_fault_ = false;
        session_.disconnect();
        proofs_ = {};
        proof_index_ = 0;
        have_authenticated_rx_.store(false, std::memory_order_release);
        drive_session_observed_.store(0, std::memory_order_release);
        channel_.stop();
        channel_.replace_session(0);
        decoder_.set_session(epoch_);
        scheduler_.clear();
        current_size_ = current_offset_ = 0;
        last_rx_ms_ = 0;
        last_authenticated_rx_ms_.store(0, std::memory_order_relaxed);
        have_authenticated_rx_.store(false, std::memory_order_release);
        next_state_ms_ = next_hardware_ms_ = 0;
        sync_pending_ = true;
        return queue_caps();
    }

    bool queue_caps() {
        Record record{};
        record.channel = Channel::BootCaps;
        record.authenticated = key_available_;
        record.epoch = 0;
        record.seq = 0;
        record.length = 32;
        write_u16(record.payload, 0x4B32);
        record.payload[2] = 1;
        record.payload[3] = 0;
        write_u32(record.payload + 4, boot_id_);
        size_t build_size = std::min(std::strlen(build_id_), size_t(15));
        std::memcpy(record.payload + 8, build_id_, build_size);
        write_u32(record.payload + 24,
                  key_available_ ? configured_capabilities_ : 0);
        write_u32(record.payload + 28,
                  key_available_ ? (configured_status_flags_ | kStatusDriveKeyPresent) : 0);
        if (!key_available_) {
            // The sole unsigned record has fixed display-only values; it does
            // not reveal a device boot ID, capabilities, or an authority bit.
            write_u32(record.payload + 4, 0);
            std::memset(record.payload + 8, 0, 16);
            static constexpr char kUnprovisioned[] = "unprovisioned";
            std::memcpy(record.payload + 8, kUnprovisioned, sizeof(kUnprovisioned) - 1);
        }
        return scheduler_.queue_control(record);
    }

    bool queue_drive(const drive_link::Datagram& packet) {
        if (!key_available_ || !link_up_ || packet.size > kMaxPayload)
            return false;
        Record record{};
        record.channel = Channel::Drive;
        record.length = static_cast<uint16_t>(packet.size);
        std::memcpy(record.payload, packet.bytes, packet.size);
        return scheduler_.queue_control(record);
    }

    bool queue_drive_state(const drive_link::Datagram& packet) {
        if (!key_available_ || !link_up_ || packet.size > kMaxPayload) return false;
        Record record{};
        record.channel = Channel::Drive;
        record.length = static_cast<uint16_t>(packet.size);
        std::memcpy(record.payload, packet.bytes, packet.size);
        return scheduler_.replace_latest(record);
    }

    size_t encode(const Record& record, uint8_t* output, size_t capacity) {
        if (!record.authenticated)
            return encode_discovery_record(record, output, capacity);
        if (!key_available_) return 0;
        return encode_record(record, transport_key_, output, capacity);
    }

    void receive_record(const Record& record, uint32_t now_ms) {
        if (!record.authenticated || !key_available_ || record.epoch != epoch_)
            return;
        if (host_mode_fault_) return;
        if (!host_mode_latched_) {
            // A new transport epoch needs an authenticated Drive Link HELLO
            // before any host command channel can establish authority mode.
            if (record.channel != Channel::Drive) return;
        } else if (record.flags != host_mode_flags_) {
            // Observe-only is fixed by the authenticated HELLO for this USB
            // epoch. A mode change revokes the Drive Link session until the
            // physical transport is reconnected.
            host_mode_fault_ = true;
            revoke_session();
            return;
        }
        if (record.channel == Channel::LidarHeartbeat) {
            if (record.length == kStateProofSize && valid_state_proof(record.payload, now_ms)) {
                last_authenticated_rx_ms_.store(now_ms, std::memory_order_relaxed);
                have_authenticated_rx_.store(true, std::memory_order_release);
                uint8_t reply[kStateProofSize + sizeof(uint32_t)]{};
                std::memcpy(reply, record.payload, kStateProofSize);
                enqueue_latest(Channel::LidarHeartbeat, reply, sizeof(reply));
            }
            return;  // This channel never refreshes the drive lease.
        }
        if (record.channel != Channel::Drive) {
            if (record_handler_) record_handler_(handler_context_, record, now_ms);
            return;
        }
        if (record.length < drive_link::kHeaderSize + drive_link::kTagSize) return;
        const auto type = static_cast<drive_link::Type>(record.payload[5]);
        size_t packet_size = record.length;
        if (needs_state_proof(type)) {
            if (packet_size < drive_link::kHeaderSize + drive_link::kTagSize + kStateProofSize)
                return;
            packet_size -= kStateProofSize;
            if (!valid_state_proof(record.payload + packet_size, now_ms)) return;
        }
        if (packet_size > drive_link::kMaxDatagram) return;
        drive_link::Datagram packet;
        packet.size = packet_size;
        std::memcpy(packet.bytes, record.payload, record.length);
        drive_link::Datagram reply;
        const auto received = session_.receive(packet.bytes, packet.size, kLocalPeer,
                                                now_ms, reply, channel_,
                                                host_mode_latched_ &&
                                                    (host_mode_flags_ & kHostFlagObserveOnly));
        if (!host_mode_latched_ && received == drive_link::Received::Challenge) {
            host_mode_latched_ = true;
            host_mode_flags_ = record.flags;
        }
        if (received == drive_link::Received::Welcome) {
            proofs_ = {};
            proof_index_ = 0;
            have_authenticated_rx_.store(false, std::memory_order_release);
        }
        drive_session_observed_.store(session_.id(), std::memory_order_release);
        if (received == drive_link::Received::Challenge) {
            queue_drive(reply);
        } else if (received == drive_link::Received::Welcome) {
            if (queue_drive(reply)) next_state_ms_ = now_ms;
        }
    }

    struct StateProof {
        uint32_t session = 0;
        uint32_t started_ms = 0;
        uint8_t tag[kStateProofSize]{};
    };

    void remember_state_proof() {
        const auto& record = current_record_;
        if (record.channel != Channel::Drive ||
            record.length < drive_link::kHeaderSize + drive_link::kTagSize ||
            record.payload[5] != static_cast<uint8_t>(drive_link::Type::State)) return;
        const uint32_t id = drive_link::read_u32(record.payload + 8);
        if (!id || id != session_.id()) return;
        auto& proof = proofs_[proof_index_++ % proofs_.size()];
        proof.session = id;
        proof.started_ms = current_started_ms_;
        std::memcpy(proof.tag, record.payload + record.length - drive_link::kTagSize,
                    kStateProofSize);
    }

    bool valid_state_proof(const uint8_t* tag, uint32_t now_ms) const {
        for (const auto& proof : proofs_) {
            if (proof.session && proof.session == session_.id() &&
                static_cast<uint32_t>(now_ms - proof.started_ms) < 150u &&
                std::memcmp(tag, proof.tag, kStateProofSize) == 0) return true;
        }
        return false;
    }

    void revoke_session() {
        session_.disconnect();
        proofs_ = {};
        proof_index_ = 0;
        have_authenticated_rx_.store(false, std::memory_order_release);
        drive_session_observed_.store(0, std::memory_order_release);
        channel_.stop();
        channel_.replace_session(0);
    }

    Stream& stream_;
    const ITelemetrySource& telemetry_;
    RemoteMailbox<Lock>& channel_;
    const char* drive_secret_;
    drive_link::HmacSha256 transport_key_{""};
    Decoder decoder_{nullptr};
    drive_link::Session session_;
    RandomId random_;
    const uint32_t boot_id_;
    const char* build_id_;
    const uint32_t configured_capabilities_;
    uint32_t configured_status_flags_;
    TxScheduler scheduler_;
    void* handler_context_ = nullptr;
    RecordHandler record_handler_ = nullptr;
    Record current_record_{};
    std::array<uint8_t, kMaxEncodedFrame + 1> current_frame_{};
    uint32_t epoch_ = 0;
    uint32_t previous_epoch_ = 0;
    uint32_t outer_tx_seq_ = 0;
    uint32_t last_rx_ms_ = 0;
    std::atomic<uint32_t> last_authenticated_rx_ms_{0};
    std::atomic<bool> link_up_observed_{false};
    std::atomic<uint32_t> transport_epoch_observed_{0};
    std::atomic<uint32_t> drive_session_observed_{0};
    uint32_t next_state_ms_ = 0;
    uint32_t next_hardware_ms_ = 0;
    std::array<StateProof, 4> proofs_{};
    size_t proof_index_ = 0;
    uint32_t current_started_ms_ = 0;
    size_t current_size_ = 0;
    size_t current_offset_ = 0;
    bool key_available_ = false;
    bool link_up_ = false;
    bool sync_pending_ = false;
    bool host_mode_latched_ = false;
    uint8_t host_mode_flags_ = 0;
    bool host_mode_fault_ = false;
    std::atomic<bool> have_authenticated_rx_{false};
};

}  // namespace usb_link
