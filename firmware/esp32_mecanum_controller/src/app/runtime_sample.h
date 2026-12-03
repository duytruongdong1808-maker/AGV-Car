#pragma once

#include <cstdint>

#include "hardware_map.h"

struct OrcHardwareStatus {
    bool motor_driver_ready = false;
    bool motor_driver_io_ok = false;
    bool ps4_receiver_ready = false;
    bool ps4_connected = false;
    uint8_t ps4_packet_bytes = 0;
    uint8_t ps4_status_byte = 0;
    bool imu_ready = false;
    bool imu_sample_valid = false;
};

struct ControlGamepadSample {
    int leftX = 0;
    int leftY = 0;
    int rightX = 0;
    int leftTriggerAnalog = 0;
    int rightTriggerAnalog = 0;
    bool circle = false;
    int rightY = 0;
    bool other_button = false;
    bool cross = false;
    bool triangle = false;

    bool active() const {
        const int dz = orc_profile::kTeleopDeadzonePercent;
        return leftX < -dz || leftX > dz || leftY < -dz || leftY > dz ||
               rightX < -dz || rightX > dz || rightY < -dz || rightY > dz ||
               leftTriggerAnalog || rightTriggerAnalog || circle || other_button || cross || triangle;
    }
};

struct OrcHardwareSample {
    bool gamepad_live = false;
    bool gamepad_connected = false;
    uint32_t gamepad_packet_us = 0;
    ControlGamepadSample gamepad{};
    bool encoder_sample_valid = false;
    uint32_t encoder_sample_us = 0;
    int32_t raw_e1_ticks = 0;
    int32_t raw_e2_ticks = 0;
    bool gyro_sample_valid = false;
    float gyro_z_sensor_radps = 0.0f;
    float battery_v = 0.0f;
};
