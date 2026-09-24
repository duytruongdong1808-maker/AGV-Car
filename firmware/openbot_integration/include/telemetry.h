#pragma once

#include <cstdint>

#include "openbot_drive.h"

enum class OpenBotControlMode : uint8_t {
    kReceiver,
    kOpenBot,
};

struct OpenBotTelemetrySnapshot {
    uint32_t uptime_ms = 0;
    OpenBotControlMode mode = OpenBotControlMode::kReceiver;
    bool driver_ready = false;
    bool receiver_ready = false;
    bool controller_connected = false;
    uint8_t receiver_packet_bytes = 0;
    uint8_t receiver_status = 0;
    bool heartbeat_active = false;
    uint32_t heartbeat_age_ms = 0;
    uint32_t heartbeat_timeout_ms = 0;
    bool motors_stopped = true;
    int receiver_left_x = 0;
    int receiver_left_y = 0;
    int phone_left = 0;
    int phone_right = 0;
    openbot_drive::WheelCommand logical_wheels{};
    bool driver_measurements_valid = false;
    float battery_v = 0.0f;
    int32_t e1_raw = 0;
    int32_t e2_raw = 0;
    int32_t e1_delta = 0;
    int32_t e2_delta = 0;
    float e1_rpm = 0.0f;
    float e2_rpm = 0.0f;
    uint32_t valid_command_count = 0;
    uint32_t invalid_command_count = 0;
};

#ifdef ARDUINO

#include <Arduino.h>

class OpenBotTelemetryReporter {
 public:
    explicit OpenBotTelemetryReporter(Print& out) : out_(out) {}
    void print(const OpenBotTelemetrySnapshot& snapshot) const;

 private:
    Print& out_;
};

#endif  // ARDUINO

