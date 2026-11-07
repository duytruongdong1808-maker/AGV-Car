#pragma once

#include <cstddef>
#include <cstdint>
#include "packet_sequence.h"
#include "packet_speed.h"

namespace lidar {

struct PacketDiagnostics {
    uint32_t invalid_data_readings = 0;
    uint32_t strength_warnings = 0;
    uint32_t zero_distances = 0;
    uint32_t usable_readings = 0;
    uint32_t index_transitions = 0;
    uint32_t invalid_indices = 0;
    uint32_t duplicate_indices = 0;
    uint32_t backward_indices = 0;
    uint32_t zero_speed_packets = 0;

    // The LDS driver calls this only after CRC passes. Return true only for a
    // positive-speed first/forward packet with a valid XV11-family index.
    bool observe_checksum_valid(const uint8_t* packet, size_t length) {
        constexpr size_t kFirstReading = 4;
        constexpr size_t kReadingBytes = 4;
        constexpr size_t kQuadCount = 4;
        if (!packet || length != kLds02rrPacketLength || packet[0] != 0xfa) {
            ++invalid_indices;
            return false;
        }

        const bool speed_valid = packet_has_positive_scan_speed(packet, length);
        if (!speed_valid) ++zero_speed_packets;
        const PacketIndexResult index_result = sequence_.observe(packet[1], speed_valid);
        switch (index_result) {
            case PacketIndexResult::Invalid:
                ++invalid_indices;
                return false;
            case PacketIndexResult::Duplicate:
                ++duplicate_indices;
                break;
            case PacketIndexResult::Backward:
                ++index_transitions;
                ++backward_indices;
                break;
            case PacketIndexResult::First:
                break;
            case PacketIndexResult::Forward:
                if (speed_valid) ++index_transitions;
                break;
        }

        for (size_t reading = 0; reading < kQuadCount; ++reading) {
            const size_t offset = kFirstReading + reading * kReadingBytes;
            const uint8_t distance_low = packet[offset];
            const uint8_t distance_high_flags = packet[offset + 1];
            if (distance_high_flags & 0x80) ++invalid_data_readings;
            if (distance_high_flags & 0x40) ++strength_warnings;
            const uint16_t distance = static_cast<uint16_t>(distance_low) |
                (static_cast<uint16_t>(distance_high_flags & 0x3f) << 8);
            if (distance == 0)
                ++zero_distances;
            if ((distance_high_flags & 0xc0) == 0 && distance != 0)
                ++usable_readings;
        }
        return speed_valid && packet_index_accepted(index_result);
    }

    // Keep boot-lifetime diagnostics while establishing a fresh sequence for
    // each explicit motor run.
    void reset_sequence() { sequence_.reset(); }

private:
    PacketIndexSequence sequence_;
};

// The vendor emits four point callbacks immediately after each packet callback.
// Keep their acceptance coupled to that exact packet's validation result.
class PacketCallbackGate {
public:
    void begin_packet(bool measurement_valid) { allow_points_ = measurement_valid; }
    bool allow_points() const { return allow_points_; }

private:
    bool allow_points_ = false;
};

}  // namespace lidar
