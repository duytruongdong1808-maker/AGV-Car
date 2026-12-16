#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "drive_link/hmac_sha256.h"

namespace usb_link {

constexpr uint8_t kVersion = 1;
constexpr size_t kHeaderSize = 18;
constexpr size_t kTagSize = 32;
constexpr size_t kMaxPayload = 512;
constexpr size_t kMaxRawRecord = kHeaderSize + kMaxPayload + kTagSize;
constexpr size_t kMaxEncodedFrame = kMaxRawRecord + kMaxRawRecord / 254 + 2;
constexpr uint8_t kHostFlagObserveOnly = 1u << 0;
constexpr uint8_t kKnownFlags = kHostFlagObserveOnly;

enum class Channel : uint8_t {
    BootCaps = 1,
    Drive = 2,
    Scan = 3,
    Hardware = 4,
    LidarRequest = 5,
    LidarResult = 6,
    LidarStatus = 7,
    LidarHeartbeat = 8,
};

struct Record {
    Channel channel = Channel::BootCaps;
    uint32_t epoch = 0;
    uint32_t seq = 0;
    uint16_t length = 0;
    uint8_t flags = 0;
    uint8_t payload[kMaxPayload]{};
    bool authenticated = true;
};

inline bool valid_channel(uint8_t channel) {
    return channel >= static_cast<uint8_t>(Channel::BootCaps) &&
           channel <= static_cast<uint8_t>(Channel::LidarHeartbeat);
}

inline uint16_t read_u16(const uint8_t* data) {
    return static_cast<uint16_t>(data[0]) |
           static_cast<uint16_t>(static_cast<uint16_t>(data[1]) << 8);
}

inline uint32_t read_u32(const uint8_t* data) {
    return static_cast<uint32_t>(data[0]) |
           (static_cast<uint32_t>(data[1]) << 8) |
           (static_cast<uint32_t>(data[2]) << 16) |
           (static_cast<uint32_t>(data[3]) << 24);
}

inline void write_u16(uint8_t* data, uint16_t value) {
    data[0] = static_cast<uint8_t>(value);
    data[1] = static_cast<uint8_t>(value >> 8);
}

inline void write_u32(uint8_t* data, uint32_t value) {
    data[0] = static_cast<uint8_t>(value);
    data[1] = static_cast<uint8_t>(value >> 8);
    data[2] = static_cast<uint8_t>(value >> 16);
    data[3] = static_cast<uint8_t>(value >> 24);
}

inline bool valid_discovery_payload(const uint8_t* payload, uint16_t length) {
    static constexpr char kUnprovisioned[] = "unprovisioned";
    if (!payload || length != 32 || read_u16(payload) != 0x4B32 ||
        payload[2] != 1 || payload[3] != 0 || read_u32(payload + 4) != 0 ||
        std::memcmp(payload + 8, kUnprovisioned, sizeof(kUnprovisioned) - 1) != 0 ||
        read_u32(payload + 24) != 0 || read_u32(payload + 28) != 0)
        return false;
    for (size_t i = sizeof(kUnprovisioned) - 1; i < 16; ++i)
        if (payload[8 + i] != 0) return false;
    return true;
}

inline bool derive_usb_key(const char* drive_secret, char output[65]) {
    if (!drive_secret || !output || std::strlen(drive_secret) < 32) return false;
    for (const auto* byte = reinterpret_cast<const uint8_t*>(drive_secret); *byte; ++byte)
        if (*byte > 0x7f) return false;
    static constexpr char kContext[] = "ORC-USB-TRANSPORT-v1";
    static constexpr char kHex[] = "0123456789abcdef";
    const drive_link::HmacSha256 root(drive_secret);
    uint8_t digest[32]{};
    root.sign(reinterpret_cast<const uint8_t*>(kContext), sizeof(kContext) - 1, digest);
    for (size_t i = 0; i < sizeof(digest); ++i) {
        output[2 * i] = kHex[digest[i] >> 4];
        output[2 * i + 1] = kHex[digest[i] & 0x0f];
    }
    output[64] = '\0';
    return true;
}

inline size_t cobs_encode(const uint8_t* input, size_t size, uint8_t* output,
                          size_t capacity) {
    const size_t maximum = size + size / 254 + 1;
    if (!input || !output || capacity < maximum) return 0;

    size_t code_index = 0;
    size_t write_index = 1;
    uint8_t code = 1;
    for (size_t read_index = 0; read_index < size; ++read_index) {
        const uint8_t byte = input[read_index];
        if (byte == 0) {
            output[code_index] = code;
            code_index = write_index++;
            code = 1;
        } else {
            output[write_index++] = byte;
            ++code;
            if (code == 0xFF) {
                output[code_index] = code;
                code_index = write_index++;
                code = 1;
            }
        }
    }
    output[code_index] = code;
    return write_index;
}

inline bool cobs_decode(const uint8_t* input, size_t size, uint8_t* output,
                        size_t capacity, size_t& output_size) {
    output_size = 0;
    if (!input || !output || !size) return false;
    size_t offset = 0;
    while (offset < size) {
        const uint8_t code = input[offset++];
        if (!code) return false;
        const size_t count = static_cast<size_t>(code - 1);
        if (offset + count > size || output_size + count > capacity) return false;
        if (count) std::memcpy(output + output_size, input + offset, count);
        output_size += count;
        offset += count;
        if (code != 0xFF && offset < size) {
            if (output_size >= capacity) return false;
            output[output_size++] = 0;
        }
    }
    return true;
}

inline size_t encode_record(const Record& record, const drive_link::HmacSha256& key,
                            uint8_t* output, size_t capacity) {
    const uint8_t channel = static_cast<uint8_t>(record.channel);
    if (!record.authenticated || !output || !valid_channel(channel) ||
        record.length > kMaxPayload || !record.epoch ||
        (record.flags & ~kKnownFlags))
        return 0;
    const size_t body_size = kHeaderSize + record.length;
    const size_t raw_size = body_size + kTagSize;
    const size_t maximum_encoded = raw_size + raw_size / 254 + 2;
    if (capacity < maximum_encoded) return 0;

    uint8_t raw[kMaxRawRecord]{};
    std::memcpy(raw, "ORCU", 4);
    raw[4] = kVersion;
    raw[5] = channel;
    raw[6] = record.flags;
    raw[7] = 0;
    write_u32(raw + 8, record.epoch);
    write_u32(raw + 12, record.seq);
    write_u16(raw + 16, record.length);
    if (record.length) std::memcpy(raw + kHeaderSize, record.payload, record.length);
    key.sign(raw, body_size, raw + body_size);
    const size_t encoded_size = cobs_encode(raw, raw_size, output, capacity - 1);
    if (!encoded_size || encoded_size + 1 > capacity) return 0;
    output[encoded_size] = 0;
    return encoded_size + 1;
}

inline size_t encode_discovery_record(const Record& record, uint8_t* output,
                                     size_t capacity) {
    if (record.authenticated || record.channel != Channel::BootCaps || record.epoch ||
        record.seq || record.flags ||
        !valid_discovery_payload(record.payload, record.length) || !output)
        return 0;
    const size_t body_size = kHeaderSize + record.length;
    const size_t raw_size = body_size + kTagSize;
    const size_t maximum_encoded = raw_size + raw_size / 254 + 2;
    if (capacity < maximum_encoded) return 0;
    uint8_t raw[kMaxRawRecord]{};
    std::memcpy(raw, "ORCU", 4);
    raw[4] = kVersion;
    raw[5] = static_cast<uint8_t>(Channel::BootCaps);
    raw[6] = 0;
    raw[7] = 0;
    write_u32(raw + 8, 0);
    write_u32(raw + 12, 0);
    write_u16(raw + 16, record.length);
    std::memcpy(raw + kHeaderSize, record.payload, record.length);
    std::memset(raw + body_size, 0, kTagSize);
    const size_t encoded_size = cobs_encode(raw, raw_size, output, capacity - 1);
    if (!encoded_size || encoded_size + 1 > capacity) return 0;
    output[encoded_size] = 0;
    return encoded_size + 1;
}

class Decoder {
public:
    explicit Decoder(const drive_link::HmacSha256* key = nullptr, uint32_t expected_epoch = 0,
                     uint32_t after_seq = 0)
        : key_(key), expected_epoch_(expected_epoch), last_seq_(after_seq),
          epoch_bound_(expected_epoch != 0), has_sequence_(after_seq != 0) {}

    void set_session(uint32_t epoch, uint32_t after_seq = 0) {
        expected_epoch_ = epoch;
        last_seq_ = after_seq;
        epoch_bound_ = epoch != 0;
        has_sequence_ = after_seq != 0;
        reset_partial();
    }

    void reset_partial() {
        encoded_size_ = 0;
        dropping_ = false;
    }

    void discard_partial() {
        encoded_size_ = 0;
        dropping_ = true;
    }

    bool has_partial() const { return encoded_size_ != 0 || dropping_; }

    template <typename Callback>
    size_t feed(const uint8_t* data, size_t size, Callback&& callback) {
        if (!data) return 0;
        size_t emitted = 0;
        for (size_t i = 0; i < size; ++i) {
            const uint8_t byte = data[i];
            if (byte == 0) {
                if (dropping_) {
                    dropping_ = false;
                    encoded_size_ = 0;
                    continue;
                }
                if (encoded_size_) {
                    Record record;
                    if (decode_frame(record)) {
                        callback(record);
                        ++emitted;
                    }
                }
                encoded_size_ = 0;
                continue;
            }
            if (dropping_) continue;
            if (encoded_size_ >= sizeof(encoded_)) {
                encoded_size_ = 0;
                dropping_ = true;
                continue;
            }
            encoded_[encoded_size_++] = byte;
        }
        return emitted;
    }

private:
    static bool sequence_after(uint32_t sequence, uint32_t previous) {
        const uint32_t delta = sequence - previous;
        return delta != 0 && delta < 0x80000000u;
    }

    bool decode_frame(Record& record) {
        uint8_t raw[kMaxRawRecord]{};
        size_t raw_size = 0;
        if (!cobs_decode(encoded_, encoded_size_, raw, sizeof(raw), raw_size) ||
            raw_size < kHeaderSize + kTagSize || raw_size > kMaxRawRecord)
            return false;
        if (std::memcmp(raw, "ORCU", 4) != 0 || raw[4] != kVersion ||
            !valid_channel(raw[5]) || (raw[6] & ~kKnownFlags) || raw[7] != 0)
            return false;
        const uint32_t epoch = read_u32(raw + 8);
        const uint32_t seq = read_u32(raw + 12);
        const uint16_t length = read_u16(raw + 16);
        const bool size_valid = length <= kMaxPayload &&
                                raw_size == kHeaderSize + length + kTagSize;
        const bool discovery_candidate =
            raw[5] == static_cast<uint8_t>(Channel::BootCaps) && !epoch && !seq &&
            valid_discovery_payload(raw + kHeaderSize, length) &&
            raw_size == kHeaderSize + 32 + kTagSize;
        if (!size_valid && !discovery_candidate) return false;
        const bool zero_tag = [&]() {
            uint8_t difference = 0;
            const uint8_t* tag = raw + raw_size - kTagSize;
            for (size_t i = 0; i < kTagSize; ++i) difference |= tag[i];
            return difference == 0;
        }();
        if (raw[5] == static_cast<uint8_t>(Channel::BootCaps) && !epoch && !seq &&
            !raw[6] && valid_discovery_payload(raw + kHeaderSize, length) && zero_tag) {
            record.channel = Channel::BootCaps;
            record.epoch = 0;
            record.seq = 0;
            record.length = length;
            record.flags = 0;
            record.authenticated = false;
            std::memcpy(record.payload, raw + kHeaderSize, length);
            return true;
        }
        if (!size_valid || !epoch) return false;
        if (epoch_bound_ && epoch != expected_epoch_) return false;
        if (has_sequence_ && !sequence_after(seq, last_seq_)) return false;
        if (!has_sequence_ && !seq) return false;
        if (!key_ || !key_->verify(raw, raw_size - kTagSize, raw + raw_size - kTagSize))
            return false;

        record.channel = static_cast<Channel>(raw[5]);
        record.epoch = epoch;
        record.seq = seq;
        record.length = length;
        record.flags = raw[6];
        record.authenticated = true;
        if (length) std::memcpy(record.payload, raw + kHeaderSize, length);
        expected_epoch_ = epoch;
        epoch_bound_ = true;
        last_seq_ = seq;
        has_sequence_ = true;
        return true;
    }

    const drive_link::HmacSha256* key_ = nullptr;
    uint32_t expected_epoch_ = 0;
    uint32_t last_seq_ = 0;
    bool epoch_bound_ = false;
    bool has_sequence_ = false;
    uint8_t encoded_[kMaxEncodedFrame - 1]{};
    size_t encoded_size_ = 0;
    bool dropping_ = false;
};

static_assert(kMaxEncodedFrame == 566, "USB frame bound changed; update shared vectors");

}  // namespace usb_link
