#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace lidar {

constexpr size_t kLds02rrPacketLength = 22;

inline uint16_t packet_scan_speed_raw(const uint8_t* packet, size_t length) {
    if (!packet || length <= 3) return 0;
    return static_cast<uint16_t>(packet[2]) |
           (static_cast<uint16_t>(packet[3]) << 8);
}

constexpr bool positive_scan_speed_raw(uint16_t speed_raw) {
    return speed_raw > 0;
}

inline bool positive_scan_speed_hz(float scan_hz) {
    return std::isfinite(scan_hz) && scan_hz > 0.0f;
}

inline bool packet_has_positive_scan_speed(const uint8_t* packet, size_t length) {
    return packet && length == kLds02rrPacketLength && packet[0] == 0xfa &&
           positive_scan_speed_raw(packet_scan_speed_raw(packet, length));
}

}  // namespace lidar
