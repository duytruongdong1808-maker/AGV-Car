#pragma once

#include <cstdint>

namespace lidar {

constexpr uint8_t kLdsPacketIndexFirst = 0xa0;
constexpr uint8_t kLdsPacketIndexLast = 0xf9;
constexpr uint8_t kLdsPacketIndexCount = 90;

enum class PacketIndexResult : uint8_t {
    Invalid,
    First,
    Forward,
    Duplicate,
    Backward,
};

inline bool packet_index_accepted(PacketIndexResult result) {
    return result == PacketIndexResult::First ||
           result == PacketIndexResult::Forward;
}

// Shared framing policy for the driver and runtime diagnostics. Modulo-90
// forward gaps of up to 44 packets are accepted. A half-turn is ambiguous, so
// deltas 45..89 are rejected and do not advance the accepted baseline.
class PacketIndexSequence {
public:
    PacketIndexResult observe(uint8_t packet_index) {
        if (packet_index < kLdsPacketIndexFirst ||
            packet_index > kLdsPacketIndexLast) {
            return PacketIndexResult::Invalid;
        }

        const uint8_t index = packet_index - kLdsPacketIndexFirst;
        if (!have_previous_) {
            previous_ = index;
            have_previous_ = true;
            return PacketIndexResult::First;
        }
        const uint8_t delta = static_cast<uint8_t>(
            (index + kLdsPacketIndexCount - previous_) % kLdsPacketIndexCount);
        if (delta == 0)
            return PacketIndexResult::Duplicate;
        if (delta >= kLdsPacketIndexCount / 2)
            return PacketIndexResult::Backward;

        previous_ = index;
        return PacketIndexResult::Forward;
    }

    void reset() {
        previous_ = 0;
        have_previous_ = false;
    }

private:
    uint8_t previous_ = 0;
    bool have_previous_ = false;
};

}  // namespace lidar
