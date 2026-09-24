#pragma once

#include <cstddef>
#include <cstring>

namespace gesture_auth {

constexpr std::size_t kTokenHexLength = 64;
constexpr char kBearerPrefix[] = "Bearer ";
constexpr std::size_t kBearerPrefixLength = sizeof(kBearerPrefix) - 1;

inline bool token_is_configured(const char* token) {
    if (token == nullptr || std::strlen(token) != kTokenHexLength) return false;
    for (std::size_t i = 0; i < kTokenHexLength; ++i) {
        const char value = token[i];
        const bool digit = value >= '0' && value <= '9';
        const bool lower = value >= 'a' && value <= 'f';
        const bool upper = value >= 'A' && value <= 'F';
        if (!digit && !lower && !upper) return false;
    }
    return true;
}

inline bool accepts_bearer(const char* token, const char* header,
                           std::size_t header_length) {
    if (!token_is_configured(token) || header == nullptr ||
        header_length != kBearerPrefixLength + kTokenHexLength ||
        std::memcmp(header, kBearerPrefix, kBearerPrefixLength) != 0) {
        return false;
    }

    unsigned char difference = 0;
    for (std::size_t i = 0; i < kTokenHexLength; ++i) {
        difference |= static_cast<unsigned char>(
            token[i] ^ header[kBearerPrefixLength + i]);
    }
    return difference == 0;
}

}  // namespace gesture_auth
