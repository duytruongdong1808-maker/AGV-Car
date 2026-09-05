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
// ESP32-S3 mecanum firmware — entry point
// ============================================================================
//
// This file is deliberately thin.  Everything worth testing lives in the pure
// libraries under lib/ and runs on a laptop through `pio test -e native`; what
// remains here is the part that cannot exist without a board: pin setup, the
// micro-ROS session, and the wall clock.
//
// Not compiled for the native test environment (test_build_src = false).
//
// STATE OF THIS FILE — read before flashing anything:
//   * The control loop, failsafe and mecanum kinematics are complete and
//     covered by native tests.
//   * The micro-ROS transport is NOT here yet.  It needs the board in hand
//     (Phase 0 gives the pinout, Phase 2 wires the drivers), so /cmd_vel is
//     currently fed by nothing and the loop therefore holds the wheels stopped
//     with kNeverCommanded.  That is the correct behaviour for a robot whose
//     command source does not exist.
//   * Motors are driven through NullMotors below, not real PWM.  Esp32Motors
//     lands in Phase 2 once hardware_map.h has real pin numbers.
//
// In other words: this builds and runs safely on a board today, and does not
// pretend to drive one.

#ifdef ARDUINO

#include <Arduino.h>

#include "control_loop.h"
#include "hardware_map.h"
#include "interfaces.h"
#include "mecanum.h"
#include "robot_config.h"

namespace {

// Stand-in until Phase 0 produces the pinout and Phase 2 writes Esp32Motors.
// It accepts commands and discards them, so the control loop and its failsafe
// can be exercised on real hardware timing without any risk of movement.
class NullMotors : public IMotors {
public:
    void set_velocity(int motor_id, float duty) override {
        if (motor_id >= 0 && motor_id < 4) {
            duty_[motor_id] = duty;
        }
    }
    float get_commanded_duty(int motor_id) const override {
        return (motor_id >= 0 && motor_id < 4) ? duty_[motor_id] : 0.0f;
    }
    void stop_all() override {
        for (int i = 0; i < 4; ++i) {
            duty_[i] = 0.0f;
        }
    }

private:
    float duty_[4] = {0.0f, 0.0f, 0.0f, 0.0f};
};

NullMotors g_motors;
MecanumKinematics g_kinematics(WHEEL_BASE_X_M, WHEEL_BASE_Y_M);
ControlLoop g_loop(g_motors, g_kinematics,
                   /*max_wheel_velocity=*/1.0f,
                   /*hardware_measured=*/hardware_map_is_valid());

constexpr uint32_t kLoopPeriodUs = 1000000u / CONTROL_LOOP_FREQ_HZ;
uint32_t g_next_tick_us = 0;

const char* stop_reason_name(StopReason reason) {
    switch (reason) {
        case StopReason::kNone: return "driving";
        case StopReason::kNeverCommanded: return "no command received yet";
        case StopReason::kCommandTimeout: return "command lease expired";
        case StopReason::kAgentDisconnected: return "micro-ROS agent lost";
        case StopReason::kHardwareNotMeasured: return "hardware_map.h unmeasured";
    }
    return "unknown";
}

}  // namespace

void setup() {
    Serial.begin(115200);
    delay(500);

    Serial.println("\n=== ESP32-S3 mecanum firmware ===");

    if (!hardware_map_is_valid()) {
        // Do NOT halt here. The control loop already refuses to drive motors
        // while the map holds sentinels, and staying alive lets whoever is
        // bringing the board up read this message over and over instead of
        // wondering why the board looks dead.
        Serial.println("WARN: hardware_map.h still contains sentinel values.");
        Serial.println("      Motors stay disabled until it is filled in.");
        Serial.println("      See docs/hardware/checklist-ngay-co-board.md");
    } else {
        Serial.println("OK: hardware parameters measured.");
    }

    Serial.println("NOTE: micro-ROS transport arrives in Phase 2; /cmd_vel has");
    Serial.println("      no publisher yet, so the failsafe holds the wheels.");

    g_next_tick_us = micros();
}

void loop() {
    // Fixed-rate scheduling without delay(): delay() would block the whole
    // core, and once micro-ROS lands it needs this loop free to service the
    // session between control ticks.
    const uint32_t now_us = micros();
    if (static_cast<int32_t>(now_us - g_next_tick_us) < 0) {
        return;
    }
    g_next_tick_us += kLoopPeriodUs;

    // Phase 2 replaces this with the real session state; until a transport
    // exists there is no agent, and the loop reports that rather than
    // pretending otherwise.
    g_loop.set_agent_connected(false);

    const StopReason reason = g_loop.update(now_us);

    static uint32_t last_report_us = 0;
    if (now_us - last_report_us >= 1000000u) {
        last_report_us = now_us;
        Serial.printf("[status] %s\n", stop_reason_name(reason));
    }
}

#endif  // ARDUINO
