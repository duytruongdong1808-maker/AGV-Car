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

// Step 1 of 4: find the onboard 6-axis IMU.
//
// Reads only. An I2C scan drives SDA/SCL, which are open-drain with pull-ups,
// so a wrong guess produces no bus activity rather than a short.
//
// The ORC Control Hub is advertised as having an integrated 6-axis gyro and
// accelerometer, but not which chip. The address alone does not settle it -
// MPU6050, ICM-42670 and QMI8658 all live at 0x68/0x69 or 0x6A/0x6B - so this
// also reads each candidate's identity register and prints the raw value.
// Record BOTH the address and the ID byte: the driver in Phase 3 depends on
// which family it actually is, and the register maps are not compatible.

#include <Arduino.h>
#include <Wire.h>

namespace {

// Candidate SDA/SCL pairs. ESP32-S3 routes I2C through the GPIO matrix, so any
// pin can serve; these are the pairs worth trying first, ending with the
// Arduino core defaults. Add pairs here if the board silkscreen suggests
// others.
struct BusCandidate {
    int sda;
    int scl;
};

constexpr BusCandidate kBuses[] = {
    {8, 9}, {4, 5}, {6, 7}, {1, 2}, {10, 11}, {13, 14}, {15, 16}, {17, 18},
};

struct KnownDevice {
    uint8_t address;
    uint8_t id_register;
    const char* name;
    uint8_t expected_id;
};

// expected_id is a hint for the report, not a filter: an unexpected value is
// printed rather than discarded, because guessing wrong here is exactly the
// failure this step exists to prevent.
constexpr KnownDevice kKnown[] = {
    {0x68, 0x75, "MPU6050/MPU6500 (WHO_AM_I)", 0x68},
    {0x69, 0x75, "MPU6050/MPU6500 alt addr", 0x68},
    {0x68, 0x0F, "ICM-42670-P (WHO_AM_I)", 0x67},
    {0x6A, 0x0F, "QMI8658 (WHO_AM_I)", 0x05},
    {0x6B, 0x0F, "QMI8658 alt addr / LSM6DS3", 0x00},
    {0x6A, 0x0F, "LSM6DS3 (WHO_AM_I)", 0x69},
};

bool read_register(uint8_t address, uint8_t reg, uint8_t& value) {
    Wire.beginTransmission(address);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) {
        return false;
    }
    if (Wire.requestFrom(static_cast<int>(address), 1) != 1) {
        return false;
    }
    value = static_cast<uint8_t>(Wire.read());
    return true;
}

void scan_bus(const BusCandidate& bus) {
    Serial.printf("\n--- SDA=GPIO%d  SCL=GPIO%d ---\n", bus.sda, bus.scl);

    Wire.end();
    if (!Wire.begin(bus.sda, bus.scl, 100000U)) {
        Serial.println("  bus would not initialise on this pair");
        return;
    }
    delay(50);

    int found = 0;
    for (uint8_t address = 0x08; address < 0x78; ++address) {
        Wire.beginTransmission(address);
        if (Wire.endTransmission() != 0) {
            continue;
        }
        ++found;
        Serial.printf("  device at 0x%02X\n", address);

        for (const auto& known : kKnown) {
            if (known.address != address) {
                continue;
            }
            uint8_t id = 0;
            if (read_register(address, known.id_register, id)) {
                Serial.printf("    reg 0x%02X = 0x%02X   %s (expected 0x%02X)%s\n",
                              known.id_register, id, known.name,
                              known.expected_id,
                              id == known.expected_id ? "  <== MATCH" : "");
            }
        }
    }

    if (found == 0) {
        Serial.println("  nothing responded");
    }
}

}  // namespace

void setup() {
    Serial.begin(115200);
    delay(1500);
    Serial.println("\n\n=== ORC Control Hub: I2C scan (step 1 of 4) ===");
    Serial.println("Reads only. Nothing is driven except the I2C bus itself.");
    Serial.println("Record the address AND the identity byte in");
    Serial.println("docs/hardware/orc-k2-pinout.md - the address alone does not");
    Serial.println("identify the chip, and the register maps differ.");
}

void loop() {
    for (const auto& bus : kBuses) {
        scan_bus(bus);
        delay(200);
    }
    Serial.println("\n=== sweep complete; repeating in 10 s ===");
    delay(10000);
}
