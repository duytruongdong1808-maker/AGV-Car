// I2C bus health check: reports idle SDA/SCL levels, clocks a stuck slave free
// (9 SCL pulses), then lists every responding address once per second.
#include <Arduino.h>
#include <Wire.h>

#include "hardware_map.h"
#include "drivers/local_motor_pwm.h"

namespace {

void report_idle_levels(const char* when) {
    pinMode(orc_profile::kI2cSdaPin, INPUT_PULLUP);
    pinMode(orc_profile::kI2cSclPin, INPUT_PULLUP);
    delay(2);
    Serial.printf("I2C_IDLE %s SDA(GPIO%d)=%d SCL(GPIO%d)=%d\n", when,
                  orc_profile::kI2cSdaPin, digitalRead(orc_profile::kI2cSdaPin),
                  orc_profile::kI2cSclPin, digitalRead(orc_profile::kI2cSclPin));
}

void recover_bus() {
    pinMode(orc_profile::kI2cSdaPin, INPUT_PULLUP);
    pinMode(orc_profile::kI2cSclPin, OUTPUT_OPEN_DRAIN);
    for (int i = 0; i < 9; ++i) {
        digitalWrite(orc_profile::kI2cSclPin, LOW);
        delayMicroseconds(10);
        digitalWrite(orc_profile::kI2cSclPin, HIGH);
        delayMicroseconds(10);
    }
}

}  // namespace

void setup() {
    force_hub_motor_pins_low();
    Serial.begin(115200);
    delay(1500);
    report_idle_levels("before_recovery");
    recover_bus();
    report_idle_levels("after_recovery");
    Wire.begin(orc_profile::kI2cSdaPin, orc_profile::kI2cSclPin, orc_profile::kI2cFrequencyHz);
    Wire.setTimeOut(5);
}

void loop() {
    Serial.print("I2C_SCAN found:");
    int found = 0;
    for (uint8_t address = 0x08; address < 0x78; ++address) {
        Wire.beginTransmission(address);
        if (Wire.endTransmission() == 0) {
            Serial.printf(" 0x%02X", address);
            ++found;
        }
    }
    Serial.printf(" (%d) | expect MDV2 0x54, PS4 0x55, IMU 0x68/0x69\n", found);
    delay(1000);
}
