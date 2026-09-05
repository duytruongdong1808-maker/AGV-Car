// Copyright 2026 Truong Dong Duy
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// ============================================================================
// ESP32-S3 Mecanum Robot Firmware - Main Entry Point
// ============================================================================
//
// For Arduino builds: setup() and loop() functions
// For native testing: this file is NOT compiled (see platformio.ini)

#ifdef ARDUINO

#include <Arduino.h>
#include "hardware_map.h"
#include "interfaces.h"
#include "robot_config.h"

// TODO (Phase 2): Implement hardware drivers and micro-ROS integration
// - Motor control with LEDC PWM
// - Encoder reading with PCNT
// - IMU over I2C
// - LiDAR over UART
// - micro-ROS agent subscription/publication

void setup() {
    Serial.begin(115200);
    delay(500);

    Serial.println("\n=== ESP32-S3 Mecanum Robot Firmware ===");
    Serial.println("Hardware validation...");

    if (!hardware_map_is_valid()) {
        Serial.println("ERROR: Hardware map contains sentinel values.");
        Serial.println("       See firmware/esp32_mecanum_controller/docs/hardware/checklist-ngay-co-board.md");
        while (true) {
            delay(1000);  // Halt
        }
    }

    Serial.println("OK: All parameters validated.");
    Serial.println("TODO: Implement micro-ROS integration and hardware drivers.");
}

void loop() {
    // TODO (Phase 2): Main control loop
    // - Read sensors (encoders, IMU)
    // - Process micro-ROS /cmd_vel messages
    // - Mecanum inverse kinematics
    // - PID velocity control
    // - Publish /odom, /joint_states, /imu/data_raw

    delay(20);  // 50 Hz loop rate placeholder
}

#endif  // ARDUINO
