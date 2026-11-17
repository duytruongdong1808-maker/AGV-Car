#include <Arduino.h>
#include <Wire.h>

#include "OhStemRobotics.h"
#include "firmware_build.h"
#include "hardware_map.h"
#include "drivers/local_motor_pwm.h"

using namespace ohstem::robotics;

namespace {

MotorDriverV2 driver(Wire, orc_profile::kMotorDriverAddress);
bool armed = false;

void stop_wheels() {
    driver.stop(orc_profile::kWheelPorts[0] | orc_profile::kWheelPorts[1] |
                orc_profile::kWheelPorts[2] | orc_profile::kWheelPorts[3]);
}

void pulse_wheel(int index) {
    if (!armed || index < 0 || index >= 4) return;
    const int speed = 15 * orc_profile::kWheelDirection[index];
    Serial.printf("Testing wheel %d at 15%% for 750 ms. Send any key to stop.\n", index + 1);
    driver.setMotors(orc_profile::kWheelPorts[index], speed);
    const uint32_t deadline = millis() + 750;
    while (static_cast<int32_t>(millis() - deadline) < 0) {
        if (Serial.available()) break;
        delay(10);
    }
    while (Serial.available()) Serial.read();
    stop_wheels();
    armed = false;
    Serial.println("Stopped and disarmed. Type ARM before the next port.");
}

}  // namespace

void setup() {
    force_hub_motor_pins_low();
    Serial.begin(115200);
    firmware_build::print_boot_identity(Serial);
    Wire.begin(orc_profile::kI2cSdaPin, orc_profile::kI2cSclPin,
               orc_profile::kI2cFrequencyHz);
    Serial.println("\n=== ORC wheel mapping test ===");
    Serial.println("Lift the chassis. Commands: ARM, 1=M1, 2=M2, 3=E1, 4=E2, 0=stop.");
    if (!driver.begin()) {
        Serial.println("Motor Driver V2 missing; no output will be driven.");
        return;
    }
    stop_wheels();
}

void loop() {
    if (!Serial.available()) return;
    const String command = Serial.readStringUntil('\n');
    if (command == "ARM" || command == "arm") {
        armed = true;
        Serial.println("Armed for one 750 ms low-speed pulse.");
    } else if (command == "0") {
        stop_wheels();
        armed = false;
        Serial.println("Stopped and disarmed.");
    } else if (command.length() == 1 && command[0] >= '1' && command[0] <= '4') {
        pulse_wheel(command[0] - '1');
    } else {
        Serial.println("Use ARM, 1, 2, 3, 4, or 0.");
    }
}
