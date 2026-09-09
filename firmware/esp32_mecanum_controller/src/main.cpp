#ifdef ARDUINO

#include <Arduino.h>
#include <Wire.h>

#include <cmath>

#include "OhStemRobotics.h"
#include "control_loop.h"
#include "hardware_map.h"
#include "interfaces.h"
#include "mecanum.h"
#include "teleop/ps4_mapper.h"

using namespace ohstem::robotics;

namespace {

class OhStemMotors final : public IMotors {
public:
    explicit OhStemMotors(MotorDriverV2& driver) : driver_(driver) {}

    void set_velocity(int motor_id, float duty) override {
        if (motor_id < 0 || motor_id >= 4) return;
        duty = std::fmax(-1.0f, std::fmin(1.0f, duty));
        duty_[motor_id] = duty;
        const int percent = static_cast<int>(std::lround(
            duty * 100.0f * orc_profile::kWheelDirection[motor_id]));
        driver_.setMotors(orc_profile::kWheelPorts[motor_id], percent);
    }

    float get_commanded_duty(int motor_id) const override {
        return motor_id >= 0 && motor_id < 4 ? duty_[motor_id] : 0.0f;
    }

    void stop_all() override {
        driver_.stop(orc_profile::kWheelPorts[0] | orc_profile::kWheelPorts[1] |
                     orc_profile::kWheelPorts[2] | orc_profile::kWheelPorts[3]);
        for (float& duty : duty_) duty = 0.0f;
    }

private:
    MotorDriverV2& driver_;
    float duty_[4] = {0.0f, 0.0f, 0.0f, 0.0f};
};

MotorDriverV2 g_driver(Wire, orc_profile::kMotorDriverAddress);
OhStemMotors g_motors(g_driver);
PS4GamepadReceiver g_ps4(Wire, orc_profile::kPs4ReceiverAddress);
Gamepad g_gamepad(&g_ps4);
MPU6050Sensor g_imu(Wire);

MecanumKinematics g_kinematics(orc_profile::kMeasuredWheelBaseXM,
                                orc_profile::kWheelBaseYM,
                                orc_profile::kMeasuredEffectiveWheelRadiusM);
Ps4Mapper g_ps4_mapper(Ps4MapperConfig{
    static_cast<float>(orc_profile::kTeleopDeadzonePercent),
    orc_profile::kTeleopMaxLinearMps,
    orc_profile::kTeleopMaxYawRadps,
});
Ps4MapResult g_last_teleop{};
ControlLoop g_loop(g_motors, g_kinematics,
                   orc_profile::kTeleopMaxLinearMps,
                   orc_profile::hardware_map_is_valid());

bool g_motor_driver_ready = false;
bool g_imu_ready = false;
uint32_t g_next_tick_us = 0;
uint32_t g_last_status_us = 0;

const char* stop_reason_name(StopReason reason) {
    switch (reason) {
        case StopReason::kNone: return "driving";
        case StopReason::kNeverCommanded: return "no PS4 command yet";
        case StopReason::kCommandTimeout: return "PS4 command timeout";
        case StopReason::kAgentDisconnected: return "PS4 receiver disconnected";
        case StopReason::kHardwareNotMeasured: return "calibration required";
    }
    return "unknown";
}

void scan_i2c() {
    Serial.printf("I2C: SDA=%d SCL=%d @ %lu Hz\n", orc_profile::kI2cSdaPin,
                  orc_profile::kI2cSclPin,
                  static_cast<unsigned long>(orc_profile::kI2cFrequencyHz));
    for (uint8_t address = 1; address < 0x7f; ++address) {
        Wire.beginTransmission(address);
        if (Wire.endTransmission() == 0) {
            Serial.printf("I2C device: 0x%02X\n", address);
        }
    }
}

void print_status(StopReason reason) {
    Serial.printf("[status] dir=%s translation=%.3f m/s yaw=%+.3f rad/s stop=%s | "
                  "mdv2=%s ps4=%s E1=%ld E2=%ld battery=%.1fV\n",
                  Ps4Mapper::direction_name(g_last_teleop.direction),
                  g_last_teleop.translation_speed_mps, g_last_teleop.yaw_radps,
                  stop_reason_name(reason), g_motor_driver_ready ? "ok" : "missing",
                  g_ps4.isConnected() ? "connected" : "disconnected",
                  static_cast<long>(g_driver.getEncoder(E1)),
                  static_cast<long>(g_driver.getEncoder(E2)), g_driver.battery());
    if (g_imu_ready) {
        Vec3f gyro{};
        if (g_imu.readGyro(gyro)) {
            Serial.printf("[imu] gyro dps x=%.2f y=%.2f z=%.2f\n", gyro.x, gyro.y, gyro.z);
        }
    }
}

}  // namespace

void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("\n=== ORC PlatformIO hardware profile ===");

    Wire.begin(orc_profile::kI2cSdaPin, orc_profile::kI2cSclPin,
               orc_profile::kI2cFrequencyHz);
    scan_i2c();

    g_motor_driver_ready = g_driver.begin();
    g_imu_ready = g_imu.begin();
    const bool ps4_present = g_ps4.begin();
    g_gamepad.attachReceiver(ps4_present ? &g_ps4 : nullptr);

    Serial.printf("Motor Driver V2 (0x54): %s\n", g_motor_driver_ready ? "ready" : "missing");
    Serial.printf("PS4 receiver (0x55): %s\n", ps4_present ? "ready" : "missing");
    Serial.printf("MPU6050 (0x68/0x69): %s\n", g_imu_ready ? "ready" : "missing");
    Serial.printf("Expected encoder ticks/rev: %.0f\n",
                  orc_profile::kExpectedEncoderTicksPerWheelRev);

    if (!orc_profile::hardware_map_is_valid()) {
        Serial.println("SAFETY: drive locked until vehicle_measurements.h is filled.");
        Serial.println("Need wheel-base X, effective wheel radius, and E1 ticks/rev.");
    }
    g_next_tick_us = micros();
}

void loop() {
    const uint32_t now_us = micros();
    if (static_cast<int32_t>(now_us - g_next_tick_us) < 0) return;
    g_next_tick_us += 1000000u / orc_profile::kControlLoopFrequencyHz;

#if defined(ORC_DIAGNOSTIC_ONLY)
    g_motors.stop_all();
    const StopReason reason = StopReason::kHardwareNotMeasured;
#else
    const bool gamepad_live = g_gamepad.update();
    g_loop.set_agent_connected(gamepad_live && g_motor_driver_ready);
    if (gamepad_live) {
        // Gamepad::update() still decodes the full PS4 state, including the
        // D-pad and buttons, for future features.  Teleop wheel motion uses
        // only the three stick axes below.
        const GamepadState& state = g_gamepad.state();
        g_last_teleop = g_ps4_mapper.map_with_details(
            state.leftX, state.leftY, state.rightX);
        g_loop.on_command(g_last_teleop.twist, now_us);
    }
    const StopReason reason = g_loop.update(now_us);
#endif

    if (now_us - g_last_status_us >= 1000000u) {
        g_last_status_us = now_us;
        print_status(reason);
    }
}

#endif  // ARDUINO
