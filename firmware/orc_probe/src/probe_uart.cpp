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

// Step 3 of 4: find a Grove pin pair that can receive the LD19 LiDAR.
//
// Receive only - TX is never asserted, so a candidate pin that turns out to be
// someone else's output is merely listened to, not fought.
//
// The LD19/LD06 free-runs at 230400 8N1 the moment it has power: no command is
// needed to make it talk. Frames begin 0x54 0x2C, so a correct RX pin shows
// that pattern within a second or two. Anything else on the pin shows as
// unframed bytes, which is still useful - it means the pin is wired to
// something that transmits.
//
// Power the LD19 from the Grove connector's 5 V and ground before running
// this. If it never spins up, the connector may only supply 3.3 V, and that is
// a wiring finding worth recording, not a software problem.

#include <Arduino.h>

namespace {

struct PinPair {
    int rx;
    int tx;  // wired for completeness; never driven by this sketch
};

// Candidate RX pins, deliberately drawn from the same safe set as the input
// probe: strapping, USB, flash/PSRAM and UART0 pins are all excluded.
constexpr PinPair kPairs[] = {
    {18, 17}, {16, 15}, {14, 13}, {12, 11}, {10, 9}, {8, 7}, {6, 5}, {4, 2},
    {40, 39}, {42, 41}, {48, 47},
};

constexpr uint32_t kBaud = 230400;
constexpr uint32_t kListenMs = 4000;

void listen(const PinPair& pair) {
    Serial.printf("\n--- RX=GPIO%d (TX=GPIO%d, not driven) ---\n", pair.rx, pair.tx);

    Serial1.end();
    // -1 for TX keeps this receive-only: the pin is never claimed as an output.
    Serial1.begin(kBaud, SERIAL_8N1, pair.rx, -1);
    delay(50);
    while (Serial1.available()) {
        Serial1.read();
    }

    uint8_t previous = 0;
    bool have_previous = false;
    size_t total = 0;
    size_t headers = 0;
    uint8_t preview[24];
    size_t preview_len = 0;

    const uint32_t deadline = millis() + kListenMs;
    while (millis() < deadline) {
        while (Serial1.available()) {
            const uint8_t byte = static_cast<uint8_t>(Serial1.read());
            ++total;
            if (preview_len < sizeof(preview)) {
                preview[preview_len++] = byte;
            }
            if (have_previous && previous == 0x54 && byte == 0x2C) {
                ++headers;
            }
            previous = byte;
            have_previous = true;
        }
    }

    if (total == 0) {
        Serial.println("  silence");
        return;
    }

    Serial.printf("  %u bytes, %u LD19 frame headers (0x54 0x2C)\n",
                  static_cast<unsigned>(total), static_cast<unsigned>(headers));
    Serial.print("  first bytes:");
    for (size_t i = 0; i < preview_len; ++i) {
        Serial.printf(" %02X", preview[i]);
    }
    Serial.println();
    if (headers > 0) {
        Serial.println("  <== LD19 FOUND on this pin. Record it.");
    } else {
        Serial.println("  something transmits here, but it is not LD19 framing.");
        Serial.println("  Could be the wrong baud, or another peripheral entirely.");
    }
}

}  // namespace

void setup() {
    Serial.begin(115200);
    delay(1500);
    Serial.println("\n\n=== ORC Control Hub: UART probe (step 3 of 4) ===");
    Serial.printf("RECEIVE ONLY at %lu 8N1. No pin is ever driven.\n",
                  static_cast<unsigned long>(kBaud));
    Serial.println("Connect the LD19 and give it power first; it transmits on");
    Serial.println("its own with no command needed.");
}

void loop() {
    for (const auto& pair : kPairs) {
        listen(pair);
    }
    Serial.println("\n=== sweep complete; repeating in 10 s ===");
    delay(10000);
}
