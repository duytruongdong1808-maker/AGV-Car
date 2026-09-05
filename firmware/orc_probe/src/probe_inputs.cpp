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

// Step 2 of 4: find the encoder pins, without driving anything.
//
// Every candidate GPIO is configured INPUT_PULLUP and sampled fast. Turn one
// wheel by hand; the pins whose edge counts jump are that wheel's encoder A/B
// pair. Repeat per wheel.
//
// This is the safe way round. Driving pins to see what happens risks fighting
// an output already driven by the board's own motor driver, so identification
// starts from listening and only then moves to step 4.
//
// Two encoders, not four: the ORC K2 ships 2 x DC 6V with encoder and
// 2 x DC 6V without. Expect to find exactly two A/B pairs. Finding four means
// the kit or the wiring differs from the datasheet-free assumption this whole
// plan rests on - stop and say so rather than carrying on.

#include <Arduino.h>

namespace {

// ESP32-S3 GPIO exclusions, and why each is excluded:
//   0, 3, 45, 46  strapping pins - driving or loading them changes boot mode
//   19, 20        native USB D-/D+ - touching them drops the serial link
//   26..37        SPI flash and octal PSRAM - shorting these bricks the boot
//   22..25        do not exist on this package
//   43, 44        UART0 TX/RX, in use by the very monitor printing this report
constexpr uint8_t kCandidates[] = {
    1,  2,  4,  5,  6,  7,  8,  9,  10, 11, 12, 13, 14, 15, 16, 17, 18, 21,
    38, 39, 40, 41, 42, 47, 48,
};
constexpr size_t kCandidateCount = sizeof(kCandidates) / sizeof(kCandidates[0]);

constexpr uint32_t kWindowMs = 5000;
constexpr uint32_t kSamplePeriodUs = 200;  // 5 kHz, comfortably above a hand-turned encoder

uint32_t edge_count[kCandidateCount];
uint8_t last_level[kCandidateCount];

void run_window() {
    for (size_t i = 0; i < kCandidateCount; ++i) {
        edge_count[i] = 0;
        last_level[i] = digitalRead(kCandidates[i]);
    }

    const uint32_t deadline = millis() + kWindowMs;
    while (millis() < deadline) {
        for (size_t i = 0; i < kCandidateCount; ++i) {
            const uint8_t level = digitalRead(kCandidates[i]);
            if (level != last_level[i]) {
                ++edge_count[i];
                last_level[i] = level;
            }
        }
        delayMicroseconds(kSamplePeriodUs);
    }
}

void report() {
    bool any = false;
    Serial.println("  GPIO   edges in 5 s");
    for (size_t i = 0; i < kCandidateCount; ++i) {
        if (edge_count[i] == 0) {
            continue;
        }
        any = true;
        // A floating input picks up a handful of edges from noise. A real
        // quadrature channel turned by hand produces far more, so the counts
        // are printed rather than thresholded - you decide what is signal.
        Serial.printf("  %4d   %lu%s\n", kCandidates[i],
                      static_cast<unsigned long>(edge_count[i]),
                      edge_count[i] > 20 ? "   <== likely a channel" : "");
    }
    if (!any) {
        Serial.println("  (no transitions - was a wheel actually turning?)");
    }
}

}  // namespace

void setup() {
    Serial.begin(115200);
    delay(1500);
    for (size_t i = 0; i < kCandidateCount; ++i) {
        pinMode(kCandidates[i], INPUT_PULLUP);
    }
    Serial.println("\n\n=== ORC Control Hub: input probe (step 2 of 4) ===");
    Serial.println("READS ONLY. No pin is driven by this sketch.");
    Serial.println("Turn ONE wheel by hand during each 5 s window, then read");
    Serial.println("off the two pins that counted many edges: that is its A/B");
    Serial.println("pair. Repeat for each wheel, one at a time.");
    Serial.println("Expect exactly TWO wheels to respond - the kit ships only");
    Serial.println("two encoder motors. Note the resting level of each pin too;");
    Serial.println("it tells you whether the channel is open-drain.");
}

void loop() {
    Serial.println("\n--- turn a wheel NOW (5 s window) ---");
    run_window();
    report();
    delay(3000);
}
