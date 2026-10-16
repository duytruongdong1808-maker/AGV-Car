#pragma once

#include <cstddef>
#include <cstdint>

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

    // The LDS driver calls this only after CRC passes. Return true only for a
    // complete measurement packet with a valid XV11-family index.
    bool observe_checksum_valid(const uint8_t* packet, size_t length) {
        constexpr size_t kPacketLength = 22;
        constexpr size_t kFirstReading = 4;
        constexpr size_t kReadingBytes = 4;
        constexpr size_t kQuadCount = 4;
        constexpr size_t kIndexOffset = 1;
        if (!packet || length != kPacketLength || packet[0] != 0xfa) {
            ++invalid_indices;
            have_previous_index_ = false;
            return false;
        }

        const uint8_t index_byte = packet[kIndexOffset];
        if (index_byte < 0xa0 || index_byte > 0xf9) {
            ++invalid_indices;
            have_previous_index_ = false;
            return false;
        } else {
            const uint8_t index = static_cast<uint8_t>(index_byte - 0xa0);
            if (have_previous_index_) {
                if (index == previous_index_) {
                    ++duplicate_indices;
                } else {
                    ++index_transitions;
                    const bool boundary_wrap = previous_index_ >= 85 && index <= 4;
                    if (index < previous_index_ && !boundary_wrap)
                        ++backward_indices;
                }
            }
            previous_index_ = index;
            have_previous_index_ = true;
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
        return true;
    }

private:
    uint8_t previous_index_ = 0;
    bool have_previous_index_ = false;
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
