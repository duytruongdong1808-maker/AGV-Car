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

// Step 4 of 4: work out which pin drives which motor. THE ONLY STEP THAT
// DRIVES ANYTHING.
//
// ============================ BEFORE RUNNING ==============================
//   * Put the chassis on blocks, or take the wheels off. A wheel that starts
//     turning while the robot sits on a desk drives it onto the floor.
//   * Check your candidate pins with a meter first. If a pin is already driven
//     by the board's own motor driver, this sketch and that driver will fight,
//     and the loser is silicon.
//   * Keep a hand on the power switch. Sending any character over the serial
//     monitor also stops everything immediately.
// ==========================================================================
//
// Deliberately NOT a brute-force sweep. Blindly toggling every GPIO on a board
// with no public schematic is how boards die. You must fill in kCandidates
// below by hand from what steps 1-3 and your own inspection suggest, and the
// sketch refuses to do anything until you do.
//
// Duty is capped low and each pulse is short. The goal is to see which wheel
// twitches, not to drive the robot.

#include <Arduino.h>

namespace {

// FILL THIS IN. One entry per pin you want to test, then reflash.
// Leaving it empty is the default on purpose: an unattended flash of this
// environment must not move anything.
constexpr uint8_t kCandidates[] = {
    // e.g. 4, 5, 6, 7,
};
constexpr size_t kCandidateCount = sizeof(kCandidates) / sizeof(kCandidates[0]);

// A gearmotor at 15 % duty either twitches or does nothing; either answer
// identifies the pin without spinning a wheel up to speed.
constexpr uint8_t kDutyPercent = 15;
constexpr uint32_t kDriveMs = 1500;
constexpr uint32_t kRestMs = 2000;
constexpr uint32_t kLedcFrequencyHz = 1000;
constexpr uint8_t kLedcResolutionBits = 10;
constexpr uint8_t kLedcChannel = 0;

bool aborted = false;

// Any inbound byte is a kill switch. Checked between every step and during
// every pulse, so the longest the wheels can keep moving after you hit a key
// is a few milliseconds.
bool abort_requested() {
    if (Serial.available() > 0) {
        while (Serial.available()) {
            Serial.read();
        }
        return true;
    }
    return false;
}

void all_off() {
    ledcWrite(kLedcChannel, 0);
}

void pulse(uint8_t pin) {
    Serial.printf("\n>>> driving GPIO%d at %u%% for %lu ms\n", pin, kDutyPercent,
                  static_cast<unsigned long>(kDriveMs));
    Serial.println("    watch which wheel moves; press any key to stop");

    ledcSetup(kLedcChannel, kLedcFrequencyHz, kLedcResolutionBits);
    ledcAttachPin(pin, kLedcChannel);

    const uint32_t duty =
        ((1u << kLedcResolutionBits) - 1u) * kDutyPercent / 100u;
    ledcWrite(kLedcChannel, duty);

    const uint32_t deadline = millis() + kDriveMs;
    while (millis() < deadline) {
        if (abort_requested()) {
            aborted = true;
            break;
        }
        delay(5);
    }

    all_off();
    ledcDetachPin(pin);
    // Leave the pin high-impedance rather than driven low, so it cannot fight
    // whatever the board's own driver does with it once this sketch moves on.
    pinMode(pin, INPUT);
    Serial.printf("    GPIO%d released\n", pin);
}

}  // namespace

void setup() {
    Serial.begin(115200);
    delay(2000);

    Serial.println("\n\n=== ORC Control Hub: OUTPUT probe (step 4 of 4) ===");
    Serial.println("*** THIS STEP DRIVES PINS. WHEELS OFF THE BENCH. ***");
    Serial.println("Press any key at any time to stop everything.");

    if (kCandidateCount == 0) {
        Serial.println("\nkCandidates is empty, so nothing will be driven.");
        Serial.println("Edit src/probe_outputs.cpp, list the pins you actually");
        Serial.println("want to test, and reflash. This is intentional: a blind");
        Serial.println("sweep of every GPIO on a board with no public schematic");
        Serial.println("is how boards get destroyed.");
        return;
    }

    Serial.printf("\n%u candidate pin(s). Starting in 5 s - power off now if\n",
                  static_cast<unsigned>(kCandidateCount));
    Serial.println("the wheels are still on the ground.");
    for (int i = 5; i > 0; --i) {
        Serial.printf("  %d...\n", i);
        if (abort_requested()) {
            aborted = true;
            Serial.println("aborted before driving anything");
            return;
        }
        delay(1000);
    }
}

void loop() {
    if (aborted || kCandidateCount == 0) {
        all_off();
        delay(1000);
        return;
    }

    for (size_t i = 0; i < kCandidateCount && !aborted; ++i) {
        pulse(kCandidates[i]);
        const uint32_t deadline = millis() + kRestMs;
        while (millis() < deadline && !aborted) {
            if (abort_requested()) {
                aborted = true;
            }
            delay(5);
        }
    }

    if (aborted) {
        all_off();
        Serial.println("\n*** STOPPED. Reset the board to run again. ***");
        return;
    }

    Serial.println("\n=== pass complete; repeating in 10 s ===");
    for (int i = 0; i < 100 && !aborted; ++i) {
        if (abort_requested()) {
            aborted = true;
        }
        delay(100);
    }
}
