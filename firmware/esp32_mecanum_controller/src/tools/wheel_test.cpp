#include <Arduino.h>
#include <Wire.h>

#include "OhStemRobotics.h"
#include "calibration/wheel_test_command.h"
#include "firmware_build.h"
#include "hardware_map.h"
#include "drivers/local_motor_pwm.h"

using namespace ohstem::robotics;

namespace {

MotorDriverV2 driver(Wire, orc_profile::kMotorDriverAddress);
bool armed = false;
const char* const kWheelNames[4] = {"M1", "M2", "E1", "E2"};

void stop_wheels() {
    driver.stop(orc_profile::kWheelPorts[0] | orc_profile::kWheelPorts[1] |
                orc_profile::kWheelPorts[2] | orc_profile::kWheelPorts[3]);
}

bool read_encoder(const wheel_test::Pulse& pulse, int32_t& ticks) {
    if (pulse.wheel_index < 2) return false;
    const uint8_t port = orc_profile::kWheelPorts[pulse.wheel_index];
    ticks = driver.getEncoder(port);
    return driver.communicationOk();
}

void pulse_wheel(const wheel_test::Pulse& pulse) {
    if (!armed || pulse.wheel_index >= 4) return;
    const uint8_t port = orc_profile::kWheelPorts[pulse.wheel_index];
    int32_t encoder_before = 0;
    const bool has_encoder = pulse.wheel_index >= 2;
    if (has_encoder && !read_encoder(pulse, encoder_before)) {
        stop_wheels();
        armed = false;
        Serial.println("Encoder read failed; stopped and disarmed.");
        return;
    }

    const int speed = pulse.duty_percent * orc_profile::kWheelDirection[pulse.wheel_index];
    Serial.printf("Testing %s at %u%% for %lu ms. Send any key to stop.\n",
                  kWheelNames[pulse.wheel_index],
                  static_cast<unsigned>(pulse.duty_percent),
                  static_cast<unsigned long>(pulse.duration_ms));
    driver.setMotors(port, speed);
    if (!driver.communicationOk()) {
        stop_wheels();
        armed = false;
        Serial.println("Motor command failed; stopped and disarmed.");
        return;
    }
    const uint32_t deadline = millis() + pulse.duration_ms;
    while (static_cast<int32_t>(millis() - deadline) < 0) {
        if (Serial.available()) break;
        delay(10);
    }
    while (Serial.available()) Serial.read();
    stop_wheels();
    armed = false;
    Serial.println("Stopped and disarmed. Type ARM before the next port.");

    if (has_encoder) {
        int32_t encoder_after = 0;
        if (read_encoder(pulse, encoder_after)) {
            Serial.printf("Encoder delta: %ld ticks\n",
                          static_cast<long>(encoder_after - encoder_before));
        } else {
            Serial.println("Encoder read failed after pulse.");
        }
    } else {
        Serial.println("No encoder on this wheel; count marked revolutions during the pulse.");
    }
}

}  // namespace

void setup() {
    force_hub_motor_pins_low();
    Serial.begin(115200);
    firmware_build::print_boot_identity(Serial);
    Wire.begin(orc_profile::kI2cSdaPin, orc_profile::kI2cSclPin,
               orc_profile::kI2cFrequencyHz);
    Serial.println("\n=== ORC wheel mapping test ===");
    Serial.println("Lift and secure the chassis. Commands: ARM, PULSE <1-4> <duty 1-100> <ms 100-10000>, 0=stop.");
    if (!driver.begin()) {
        Serial.println("Motor Driver V2 missing; no output will be driven.");
        return;
    }
    stop_wheels();
}

void loop() {
    if (!Serial.available()) return;
    String command = Serial.readStringUntil('\n');
    command.trim();
    if (command == "ARM" || command == "arm") {
        armed = true;
        Serial.println("Armed for one pulse. Send the exact PULSE command shown above.");
    } else if (command == "0") {
        stop_wheels();
        armed = false;
        Serial.println("Stopped and disarmed.");
    } else if (command.startsWith("PULSE")) {
        wheel_test::Pulse pulse{};
        if (!armed) {
            Serial.println("Not armed; type ARM before one pulse.");
        } else if (!wheel_test::parse_pulse_command(command.c_str(), pulse)) {
            stop_wheels();
            armed = false;
            Serial.println("Invalid pulse command; stopped and disarmed.");
        } else {
            pulse_wheel(pulse);
        }
    } else {
        stop_wheels();
        armed = false;
        Serial.println("Invalid command; stopped and disarmed.");
    }
}
