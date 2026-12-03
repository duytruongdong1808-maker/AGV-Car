#pragma once

#include <limits>

#include "hmac_sha256.h"

namespace drive_link {

constexpr size_t kHeaderSize = 20;
constexpr size_t kTagSize = 32;
constexpr size_t kMaxDatagram = 256;
constexpr uint8_t kVersion = 4;
constexpr size_t kNonceSize = 16;
// A JOIN must answer the latest CHALLENGE within this window.
constexpr uint64_t kChallengeMs = 1000;
enum class Type : uint8_t {
    Hello = 1, Welcome, Cmd, Arm, Stop, State, Challenge, Join, SetSource,
    GetBuffer, SetBuffer, BufferState
};

inline int payload_size(Type type) {
    switch (type) {
        case Type::Hello: return 16;
        case Type::Welcome: return 32;
        case Type::Cmd: return 16;
        case Type::Arm:
        case Type::Stop: return 0;
        case Type::State: return 44;
        case Type::SetSource: return 1;
        case Type::GetBuffer: return 0;
        case Type::SetBuffer:
        case Type::BufferState: return 2;
        case Type::Challenge:
        case Type::Join: return 2 * kNonceSize;
    }
    return -1;
}

inline uint16_t read_u16(const uint8_t* p) {
    return uint16_t(p[0]) | (uint16_t(p[1]) << 8);
}

inline uint32_t read_u32(const uint8_t* p) {
    return uint32_t(read_u16(p)) | (uint32_t(read_u16(p + 2)) << 16);
}

inline void put_u16(uint8_t* p, uint16_t value) {
    p[0] = value;
    p[1] = value >> 8;
}

inline void put_u32(uint8_t* p, uint32_t value) {
    put_u16(p, value);
    put_u16(p + 2, value >> 16);
}

static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);

inline float read_float(const uint8_t* p) {
    const uint32_t bits = read_u32(p);
    float value;
    std::memcpy(&value, &bits, sizeof(bits));
    return value;
}

inline void put_float(uint8_t* p, float value) {
    uint32_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    put_u32(p, bits);
}

struct Datagram {
    uint8_t bytes[kMaxDatagram]{};
    size_t size = 0;

    uint8_t* payload() { return bytes + kHeaderSize; }
    const uint8_t* payload() const { return bytes + kHeaderSize; }

    // Call after filling the payload for this type.
    void seal(const HmacSha256& key, Type type, uint32_t session, uint32_t seq) {
        const int length = payload_size(type);
        if (length < 0) {
            size = 0;
            return;
        }
        std::memcpy(bytes, "ORCD", 4);
        bytes[4] = kVersion;
        bytes[5] = static_cast<uint8_t>(type);
        put_u16(bytes + 6, 0);
        put_u32(bytes + 8, session);
        put_u32(bytes + 12, seq);
        put_u16(bytes + 16, length);
        put_u16(bytes + 18, 0);
        key.sign(bytes, kHeaderSize + length, payload() + length);
        size = kHeaderSize + length + kTagSize;
    }
};

enum class PacketStatus { Valid, Malformed, BadTag };

inline PacketStatus authenticate(const HmacSha256& key, const uint8_t* data, size_t size) {
    if (size < kHeaderSize + kTagSize || size > kMaxDatagram ||
        std::memcmp(data, "ORCD", 4) != 0 || data[4] != kVersion ||
        read_u16(data + 6) != 0 || read_u16(data + 18) != 0)
        return PacketStatus::Malformed;
    const uint16_t length = read_u16(data + 16);
    if (length != payload_size(static_cast<Type>(data[5])) ||
        size != kHeaderSize + length + kTagSize)
        return PacketStatus::Malformed;
    return key.verify(data, size - kTagSize, data + size - kTagSize)
        ? PacketStatus::Valid : PacketStatus::BadTag;
}

}  // namespace drive_link
