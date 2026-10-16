#pragma once

#include <cstdint>

// Tracks the age of the last valid controller packet. Unsigned subtraction is
// intentionally used so the comparison remains correct across uint32 wrap.
class Ps4PacketFreshness {
public:
    static constexpr uint32_t kGraceUs = 125000;

    void reset() {
        has_packet_ = false;
        last_packet_us_ = 0;
    }

    void mark_packet(uint32_t now_us) {
        has_packet_ = true;
        last_packet_us_ = now_us;
    }

    bool live(uint32_t now_us) const {
        return has_packet_ &&
               static_cast<uint32_t>(now_us - last_packet_us_) <= kGraceUs;
    }
    uint32_t last_packet_us() const { return last_packet_us_; }

private:
    bool has_packet_ = false;
    uint32_t last_packet_us_ = 0;
};
