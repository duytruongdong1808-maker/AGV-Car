#pragma once

#include <cstdint>
#include <cstring>

// LD19/LD06 2D LiDAR Protocol Parser
//
// Frame format (documented in LD19 datasheet):
//   Header: 0x54 0x2C (sync bytes)
//   Data: 12 * 3 bytes (12 points, 3 bytes each)
//   CRC8: 1 byte
//
// Each point (3 bytes):
//   byte 0: distance LSB
//   byte 1: distance MSB + confidence[3:0] in upper 4 bits
//   byte 2: angle index
//
// Parser is a state machine that accumulates bytes and validates CRC.

struct LidarPoint {
    float range;      // [m]
    float angle;      // [rad] in [0, 2*pi)
    uint8_t quality;  // 0-15
};

struct LidarFrame {
    static constexpr int MAX_POINTS = 12;
    LidarPoint points[MAX_POINTS];
    int num_points = 0;
};

class Ld19Parser {
public:
    Ld19Parser() : state_(State::SYNC_0), crc_(0), byte_count_(0) {}

    // Feed one byte to parser. Returns true if a complete frame was decoded.
    bool feed_byte(uint8_t byte, LidarFrame& out_frame) {
        switch (state_) {
            case State::SYNC_0:
                if (byte == 0x54) {
                    state_ = State::SYNC_1;
                    crc_ = byte;
                    byte_count_ = 0;
                }
                return false;

            case State::SYNC_1:
                if (byte == 0x2C) {
                    state_ = State::DATA;
                    crc_ ^= byte;
                    byte_count_ = 0;
                } else {
                    state_ = State::SYNC_0;
                }
                return false;

            case State::DATA:
                if (byte_count_ < 36) {  // 12 points * 3 bytes
                    buffer_[byte_count_] = byte;
                    crc_ ^= byte;
                    byte_count_++;
                    return false;
                } else {
                    // byte_count == 36, this is CRC
                    if (crc_ == byte) {
                        // Valid frame!
                        decode_frame(out_frame);
                        state_ = State::SYNC_0;
                        return true;
                    } else {
                        // CRC mismatch, skip
                        state_ = State::SYNC_0;
                        return false;
                    }
                }

            default:
                state_ = State::SYNC_0;
                return false;
        }
    }

    void reset() {
        state_ = State::SYNC_0;
        crc_ = 0;
        byte_count_ = 0;
    }

private:
    enum class State {
        SYNC_0,  // Waiting for 0x54
        SYNC_1,  // Waiting for 0x2C
        DATA,    // Accumulating 36 data bytes
    };

    State state_;
    uint8_t crc_;
    uint8_t byte_count_;
    uint8_t buffer_[36];

    void decode_frame(LidarFrame& frame) {
        frame.num_points = 12;
        for (int i = 0; i < 12; i++) {
            uint8_t* p = &buffer_[i * 3];

            // Extract distance (in millimeters)
            uint16_t dist_mm = (static_cast<uint16_t>(p[1] & 0x0F) << 8) | p[0];
            frame.points[i].range = dist_mm / 1000.0f;  // Convert to meters

            // Extract quality (upper 4 bits of byte 1)
            frame.points[i].quality = (p[1] >> 4) & 0x0F;

            // Extract angle (byte 2 is index [0..359])
            uint8_t angle_idx = p[2];
            frame.points[i].angle = (angle_idx / 360.0f) * 2.0f * 3.14159265f;
        }
    }
};
