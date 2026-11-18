#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace drive_link {

// SHA-256 (FIPS 180-4). All words inside a hash block are big-endian.
class Sha256 {
public:
    void update(const uint8_t* data, size_t size) {
        total_ += size;
        while (size) {
            const size_t count = std::min(size, sizeof(block_) - used_);
            std::memcpy(block_ + used_, data, count);
            data += count;
            size -= count;
            used_ += count;
            if (used_ == sizeof(block_)) {
                compress();
                used_ = 0;
            }
        }
    }

    void finish(uint8_t* digest) {
        const uint64_t bits = total_ * 8;
        block_[used_++] = 0x80;
        if (used_ > 56) {
            std::memset(block_ + used_, 0, sizeof(block_) - used_);
            compress();
            used_ = 0;
        }
        std::memset(block_ + used_, 0, 56 - used_);
        for (unsigned i = 0; i < 8; ++i) block_[63 - i] = bits >> (8 * i);
        compress();
        for (unsigned i = 0; i < 32; ++i)
            digest[i] = state_[i / 4] >> (24 - 8 * (i % 4));
    }

private:
    static uint32_t rotate(uint32_t value, unsigned count) {
        return (value >> count) | (value << (32 - count));
    }

    void compress() {
        static constexpr uint32_t constants[64] = {
            0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
            0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
            0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
            0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
            0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
            0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
            0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
            0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
        };
        uint32_t w[64];
        for (unsigned i = 0; i < 16; ++i) {
            const uint8_t* p = block_ + 4 * i;
            w[i] = (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) |
                   (uint32_t(p[2]) << 8) | p[3];
        }
        for (unsigned i = 16; i < 64; ++i) {
            const uint32_t x = w[i - 15], y = w[i - 2];
            const uint32_t s0 = rotate(x, 7) ^ rotate(x, 18) ^ (x >> 3);
            const uint32_t s1 = rotate(y, 17) ^ rotate(y, 19) ^ (y >> 10);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
        }
        uint32_t a = state_[0], b = state_[1], c = state_[2], d = state_[3];
        uint32_t e = state_[4], f = state_[5], g = state_[6], h = state_[7];
        for (unsigned i = 0; i < 64; ++i) {
            const uint32_t sum1 = rotate(e, 6) ^ rotate(e, 11) ^ rotate(e, 25);
            const uint32_t choose = (e & f) ^ (~e & g);
            const uint32_t t1 = h + sum1 + choose + constants[i] + w[i];
            const uint32_t sum0 = rotate(a, 2) ^ rotate(a, 13) ^ rotate(a, 22);
            const uint32_t majority = (a & b) ^ (a & c) ^ (b & c);
            h = g;
            g = f;
            f = e;
            e = d + t1;
            d = c;
            c = b;
            b = a;
            a = t1 + sum0 + majority;
        }
        state_[0] += a;
        state_[1] += b;
        state_[2] += c;
        state_[3] += d;
        state_[4] += e;
        state_[5] += f;
        state_[6] += g;
        state_[7] += h;
    }

    uint32_t state_[8] = {0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
                          0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
    uint64_t total_ = 0;
    uint8_t block_[64]{};
    size_t used_ = 0;
};

// RFC 2104. Cache the keyed prefix states once for both RX and TX.
class HmacSha256 {
public:
    explicit HmacSha256(const char* secret) {
        uint8_t pad[64]{};
        const auto* key = reinterpret_cast<const uint8_t*>(secret);
        const size_t size = std::strlen(secret);
        if (size > sizeof(pad)) {
            Sha256 hash;
            hash.update(key, size);
            hash.finish(pad);
        } else {
            std::memcpy(pad, key, size);
        }
        for (auto& byte : pad) byte ^= 0x36;
        inner_.update(pad, sizeof(pad));
        for (auto& byte : pad) byte ^= 0x36 ^ 0x5c;
        outer_.update(pad, sizeof(pad));
    }

    void sign(const uint8_t* data, size_t size, uint8_t* tag) const {
        Sha256 inner = inner_, outer = outer_;
        uint8_t digest[32];
        inner.update(data, size);
        inner.finish(digest);
        outer.update(digest, sizeof(digest));
        outer.finish(tag);
    }

    bool verify(const uint8_t* data, size_t size, const uint8_t* tag) const {
        uint8_t expected[32];
        sign(data, size, expected);
        volatile uint8_t difference = 0;
        for (size_t i = 0; i < sizeof(expected); ++i) difference |= expected[i] ^ tag[i];
        return difference == 0;
    }

private:
    Sha256 inner_, outer_;
};

}  // namespace drive_link
