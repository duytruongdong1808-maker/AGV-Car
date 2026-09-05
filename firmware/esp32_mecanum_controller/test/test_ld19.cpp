#include <gtest/gtest.h>
#include <cstring>
#include "ld19/ld19.h"

class Ld19ParserTest : public ::testing::Test {
protected:
    Ld19Parser parser_;
    LidarFrame frame_;
};

// Helper: create a valid frame (header + 12 points + CRC)
void create_valid_frame(uint8_t* buffer) {
    buffer[0] = 0x54;  // Header 0
    buffer[1] = 0x2C;  // Header 1
    
    // 12 points (3 bytes each)
    for (int i = 0; i < 12; i++) {
        int offset = 2 + i * 3;
        buffer[offset + 0] = (i * 50) & 0xFF;       // distance LSB
        buffer[offset + 1] = ((i * 50) >> 8) | 0x80; // distance MSB + quality
        buffer[offset + 2] = (i * 30) % 360;         // angle index
    }
    
    // Compute CRC8 (XOR of all bytes except header and CRC)
    uint8_t crc = 0x54 ^ 0x2C;
    for (int i = 0; i < 36; i++) {
        crc ^= buffer[2 + i];
    }
    buffer[38] = crc;
}

TEST_F(Ld19ParserTest, ValidFrame) {
    uint8_t buffer[39];
    create_valid_frame(buffer);
    
    bool found = false;
    for (int i = 0; i < 39; i++) {
        if (parser_.feed_byte(buffer[i], frame_)) {
            found = true;
            break;
        }
    }
    
    EXPECT_TRUE(found);
    EXPECT_EQ(frame_.num_points, 12);
    EXPECT_GT(frame_.points[0].range, 0.0f);
}

TEST_F(Ld19ParserTest, CorruptedCrc) {
    uint8_t buffer[39];
    create_valid_frame(buffer);
    buffer[38] ^= 0xFF;  // Flip CRC
    
    bool found = false;
    for (int i = 0; i < 39; i++) {
        if (parser_.feed_byte(buffer[i], frame_)) {
            found = true;
            break;
        }
    }
    
    EXPECT_FALSE(found);  // Should reject bad CRC
}

TEST_F(Ld19ParserTest, SyncLoss) {
    uint8_t buffer[39];
    create_valid_frame(buffer);
    
    // Corrupt first sync byte
    buffer[0] = 0xFF;
    
    bool found = false;
    for (int i = 0; i < 39; i++) {
        if (parser_.feed_byte(buffer[i], frame_)) {
            found = true;
            break;
        }
    }
    
    EXPECT_FALSE(found);
}

TEST_F(Ld19ParserTest, Reset) {
    parser_.reset();
    uint8_t buffer[39];
    create_valid_frame(buffer);
    
    // Feed partial frame
    for (int i = 0; i < 20; i++) {
        parser_.feed_byte(buffer[i], frame_);
    }
    
    // Reset and try again
    parser_.reset();
    bool found = false;
    for (int i = 0; i < 39; i++) {
        if (parser_.feed_byte(buffer[i], frame_)) {
            found = true;
            break;
        }
    }
    
    EXPECT_TRUE(found);
}
