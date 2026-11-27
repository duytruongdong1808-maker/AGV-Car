#pragma once

#include <cerrno>
#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <cstring>

namespace wheel_test {

struct Pulse {
    uint8_t wheel_index = 0;
    uint8_t duty_percent = 0;
    uint32_t duration_ms = 0;
};

inline bool parse_pulse_command(const char* line, Pulse& pulse) {
    if (line == nullptr || std::strncmp(line, "PULSE", 5) != 0) return false;

    const auto skip_spaces = [](const char*& text) {
        const char* start = text;
        while (*text != '\0' && std::isspace(static_cast<unsigned char>(*text))) ++text;
        return text != start;
    };
    const auto read_integer = [](const char*& text, long& value) {
        if (*text < '0' || *text > '9') return false;
        errno = 0;
        char* end = nullptr;
        const long parsed = std::strtol(text, &end, 10);
        if (end == text || errno == ERANGE) return false;
        text = end;
        value = parsed;
        return true;
    };

    const char* text = line + 5;
    long wheel = 0;
    long duty = 0;
    long duration = 0;
    if (!skip_spaces(text) || !read_integer(text, wheel) ||
        !skip_spaces(text) || !read_integer(text, duty) ||
        !skip_spaces(text) || !read_integer(text, duration)) {
        return false;
    }
    skip_spaces(text);
    if (*text != '\0' || wheel < 1 || wheel > 4 || duty < 1 || duty > 100 ||
        duration < 100 || duration > 10000) {
        return false;
    }

    pulse.wheel_index = static_cast<uint8_t>(wheel - 1);
    pulse.duty_percent = static_cast<uint8_t>(duty);
    pulse.duration_ms = static_cast<uint32_t>(duration);
    return true;
}

inline bool parse_wheel_test_command(const char* line, Pulse& pulse) {
    if (line == nullptr) return false;
    if (line[0] >= '1' && line[0] <= '4' && line[1] == '\0') {
        pulse.wheel_index = static_cast<uint8_t>(line[0] - '1');
        pulse.duty_percent = 15;
        pulse.duration_ms = 750;
        return true;
    }
    return parse_pulse_command(line, pulse);
}

template <typename Driver>
inline bool stop_and_confirm(Driver& driver, uint8_t ports) {
    driver.stop(ports);
    return driver.communicationOk();
}

}  // namespace wheel_test
