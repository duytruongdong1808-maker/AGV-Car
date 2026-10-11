#pragma once

#include <cerrno>
#include <climits>
#include <cstddef>
#include <cstdlib>
#include <cstring>

namespace openbot_protocol {

enum class CommandType {
    kNone,
    kControl,
    kFeatures,
    kHeartbeat,
    kVoltageRate,
    kWheelRate,
    kDiagnostics,
    kUnsupported,
    kInvalid,
};

struct Command {
    CommandType type = CommandType::kNone;
    int first = 0;
    int second = 0;
};

class Parser {
 public:
    static constexpr std::size_t kMaximumBodyLength = 60;

    bool feed(char input, Command& command) {
        command = {};
        if (input == '\r') return false;

        if (input == '\n') {
            if (header_ == '\0') return false;
            body_[body_length_] = '\0';
            command = parse();
            reset();
            return true;
        }

        if (header_ == '\0') {
            header_ = input;
            return false;
        }

        if (body_length_ < kMaximumBodyLength) {
            body_[body_length_++] = input;
        } else {
            overflow_ = true;
        }
        return false;
    }

    void reset() {
        header_ = '\0';
        body_length_ = 0;
        overflow_ = false;
        body_[0] = '\0';
    }

 private:
    static bool parse_integer(const char* text, int& value) {
        if (text == nullptr || *text == '\0') return false;
        errno = 0;
        char* end = nullptr;
        const long parsed = std::strtol(text, &end, 10);
        if (errno == ERANGE || end == text || *end != '\0' ||
            parsed < INT_MIN || parsed > INT_MAX) {
            return false;
        }
        value = static_cast<int>(parsed);
        return true;
    }

    Command parse() {
        if (overflow_) return {CommandType::kInvalid, 0, 0};

        switch (header_) {
            case 'f':
                return body_length_ == 0
                           ? Command{CommandType::kFeatures, 0, 0}
                           : Command{CommandType::kInvalid, 0, 0};
            case 'c': {
                char* comma = std::strchr(body_, ',');
                if (comma == nullptr || std::strchr(comma + 1, ',') != nullptr) {
                    return {CommandType::kInvalid, 0, 0};
                }
                *comma = '\0';
                int left = 0;
                int right = 0;
                if (!parse_integer(body_, left) ||
                    !parse_integer(comma + 1, right)) {
                    return {CommandType::kInvalid, 0, 0};
                }
                return {CommandType::kControl, left, right};
            }
            case 'h':
                return parse_single_integer(CommandType::kHeartbeat);
            case 'v':
                return parse_single_integer(CommandType::kVoltageRate);
            case 'w':
                return parse_single_integer(CommandType::kWheelRate);
            case '?':
                return body_length_ == 0
                           ? Command{CommandType::kDiagnostics, 0, 0}
                           : Command{CommandType::kInvalid, 0, 0};
            case 'b':
            case 'i':
            case 'l':
            case 'n':
            case 's':
                return {CommandType::kUnsupported, 0, 0};
            default:
                return {CommandType::kInvalid, 0, 0};
        }
    }

    Command parse_single_integer(CommandType type) {
        int value = 0;
        if (!parse_integer(body_, value)) {
            return {CommandType::kInvalid, 0, 0};
        }
        return {type, value, 0};
    }

    char header_ = '\0';
    char body_[kMaximumBodyLength + 1] = {};
    std::size_t body_length_ = 0;
    bool overflow_ = false;
};

}  // namespace openbot_protocol
