#pragma once

#include <cstddef>

namespace bearer_token {

constexpr std::size_t kMinimumLength = 32;

inline std::size_t length(const char* value) {
    if (value == nullptr) return 0;
    std::size_t result = 0;
    while (value[result] != '\0') ++result;
    return result;
}

inline bool configured(const char* token) {
    return length(token) >= kMinimumLength;
}

inline bool matches(const char* authorization, const char* token) {
    constexpr char kPrefix[] = "Bearer ";
    constexpr std::size_t kPrefixLength = sizeof(kPrefix) - 1;
    const std::size_t token_length = length(token);
    const std::size_t header_length = length(authorization);
    if (token_length < kMinimumLength ||
        header_length != kPrefixLength + token_length ||
        authorization == nullptr) {
        return false;
    }

    for (std::size_t i = 0; i < kPrefixLength; ++i) {
        if (authorization[i] != kPrefix[i]) return false;
    }

    unsigned char difference = 0;
    for (std::size_t i = 0; i < token_length; ++i) {
        difference |= static_cast<unsigned char>(
            authorization[kPrefixLength + i] ^ token[i]);
    }
    return difference == 0;
}

}  // namespace bearer_token
