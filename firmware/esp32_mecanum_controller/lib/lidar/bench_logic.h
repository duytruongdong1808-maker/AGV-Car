#pragma once

#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>

namespace bench {

enum class CommandType {
  Invalid,
  Help,
  Hello,
  Status,
  Ping,
  Start,
  Stop,
  Probe,
  SetTarget,
  StreamOn,
  StreamRadar,
  StreamRos,
  StreamOff
};

struct Command {
  CommandType type = CommandType::Invalid;
  float target_hz = 0.0f;
};

constexpr float kMinTargetHz = 5.0f;
constexpr float kMaxTargetHz = 6.0f;
constexpr uint32_t kStartupGraceMs = 7000;
constexpr uint32_t kFeedbackTimeoutMs = 1500;
constexpr uint32_t kSpeedCheckAfterMs = 10000;
constexpr uint32_t kProbeDurationMs = 1500;

inline bool probeExpired(uint32_t now, uint32_t started_at) {
  return static_cast<uint32_t>(now - started_at) >= kProbeDurationMs;
}

inline bool isSpace(char c) {
  return std::isspace(static_cast<unsigned char>(c)) != 0;
}

inline bool parseCommand(const char* input, Command& command) {
  command = {};
  if (input == nullptr) {
    return false;
  }

  char line[64] = {};
  const size_t length = std::strlen(input);
  if (length == 0 || length >= sizeof(line)) {
    return false;
  }

  for (size_t i = 0; i <= length; ++i) {
    line[i] = static_cast<char>(
        std::tolower(static_cast<unsigned char>(input[i])));
  }

  char* start = line;
  while (*start != '\0' && isSpace(*start)) {
    ++start;
  }
  char* end = start + std::strlen(start);
  while (end > start && isSpace(*(end - 1))) {
    --end;
  }
  *end = '\0';

  if (std::strcmp(start, "help") == 0) {
    command.type = CommandType::Help;
  } else if (std::strcmp(start, "hello") == 0) {
    command.type = CommandType::Hello;
  } else if (std::strcmp(start, "status") == 0) {
    command.type = CommandType::Status;
  } else if (std::strcmp(start, "ping") == 0) {
    command.type = CommandType::Ping;
  } else if (std::strcmp(start, "start") == 0) {
    command.type = CommandType::Start;
  } else if (std::strcmp(start, "stop") == 0) {
    command.type = CommandType::Stop;
  } else if (std::strcmp(start, "probe") == 0) {
    command.type = CommandType::Probe;
  } else if (std::strcmp(start, "stream on") == 0) {
    command.type = CommandType::StreamOn;
  } else if (std::strcmp(start, "stream off") == 0) {
    command.type = CommandType::StreamOff;
  } else if (std::strcmp(start, "stream radar") == 0) {
    command.type = CommandType::StreamRadar;
  } else if (std::strcmp(start, "stream ros") == 0) {
    command.type = CommandType::StreamRos;
  } else if (std::strncmp(start, "target", 6) == 0 &&
             isSpace(start[6])) {
    char* number = start + 6;
    while (*number != '\0' && isSpace(*number)) {
      ++number;
    }
    if (*number == '\0') {
      return false;
    }

    char* number_end = nullptr;
    const float target_hz = std::strtof(number, &number_end);
    if (number_end == number || !std::isfinite(target_hz)) {
      return false;
    }
    while (*number_end != '\0' && isSpace(*number_end)) {
      ++number_end;
    }
    if (*number_end != '\0' || target_hz < kMinTargetHz ||
        target_hz > kMaxTargetHz) {
      return false;
    }
    command.type = CommandType::SetTarget;
    command.target_hz = target_hz;
  } else {
    return false;
  }

  return true;
}

enum class StopReason {
  None,
  StartupTimeout,
  FeedbackLost,
  SpeedNotReached
};

inline uint32_t elapsedMs(uint32_t now, uint32_t then) {
  return now - then;
}

inline StopReason evaluateStop(bool active, bool has_valid_packet,
                               uint32_t now, uint32_t started_at,
                               uint32_t last_packet_at, float scan_hz,
                               float target_hz) {
  if (!active) {
    return StopReason::None;
  }
  if (!has_valid_packet &&
      elapsedMs(now, started_at) >= kStartupGraceMs) {
    return StopReason::StartupTimeout;
  }
  if (has_valid_packet &&
      elapsedMs(now, last_packet_at) >= kFeedbackTimeoutMs) {
    return StopReason::FeedbackLost;
  }
  if (elapsedMs(now, started_at) >= kSpeedCheckAfterMs &&
      scan_hz < target_hz * 0.75f) {
    return StopReason::SpeedNotReached;
  }
  return StopReason::None;
}

}  // namespace bench
