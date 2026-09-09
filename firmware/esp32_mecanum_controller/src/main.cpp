#ifdef ARDUINO

#include <Arduino.h>
#include <Wire.h>

#include <cmath>

#include "OhStemRobotics.h"
#include "control_loop.h"
#include "hardware_map.h"
#include "interfaces.h"
#include "mecanum.h"
#include "odometry/odometry.h"
#include "runtime_state.h"
#include "teleop/ps4_mapper.h"

using namespace ohstem::robotics;

namespace {

constexpr float kDegToRad = 3.14159265358979323846f / 180.0f;
constexpr int kGyroCalibrationSamples = 100;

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
                                orc_profile::kMeasuredWheelBaseYM,
                                orc_profile::kMeasuredEffectiveWheelRadiusM);
Ps4Mapper g_ps4_mapper(Ps4MapperConfig{
    static_cast<float>(orc_profile::kTeleopDeadzonePercent),
    orc_profile::kTeleopMaxLinearMps,
    orc_profile::kTeleopMaxYawRadps,
});
Ps4MapResult g_last_teleop{};

const OdometryCalibration g_odometry_calibration{
    orc_profile::kMeasuredWheelBaseXM,
    orc_profile::kMeasuredWheelBaseYM,
    orc_profile::kMeasuredEffectiveWheelRadiusM,
    orc_profile::kMeasuredEncoderTicksPerWheelRev,
    orc_profile::kMeasuredE1EncoderPolarity,
    orc_profile::kMeasuredE2EncoderPolarity,
    orc_profile::kMeasuredGyroZPolarity,
    orc_profile::kMeasuredGyroZBiasRadps,
    orc_profile::kMeasuredGyroZBiasValid,
};
Odometry g_odometry(g_odometry_calibration);

const bool g_drive_calibration_valid = orc_profile::hardware_map_is_valid();
ControlLoop g_loop(g_motors, g_kinematics,
                   orc_profile::kTeleopMaxLinearMps,
                   g_drive_calibration_valid);

RuntimeStateMachine g_runtime_state_machine;
RuntimeState g_runtime_state = RuntimeState::kCalibrationLocked;

bool g_motor_driver_ready = false;
bool g_imu_ready = false;
uint32_t g_next_tick_us = 0;
uint32_t g_last_sensor_us = 0;
uint32_t g_last_status_us = 0;

const char* stop_reason_name(StopReason reason) {
    switch (reason) {
        case StopReason::kNone: return "none/driving";
        case StopReason::kNeverCommanded: return "no PS4 command yet";
        case StopReason::kCommandTimeout: return "PS4 command timeout";
        case StopReason::kAgentDisconnected: return "PS4 receiver disconnected";
        case StopReason::kHardwareNotMeasured: return "calibration required";
        case StopReason::kDiagnosticMode: return "diagnostic mode";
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

bool active_teleop_command(const TwistCmd& twist) {
    constexpr float kCommandEpsilon = 1e-4f;
    return std::fabs(twist.vx) > kCommandEpsilon ||
           std::fabs(twist.vy) > kCommandEpsilon ||
           std::fabs(twist.wz) > kCommandEpsilon;
}

void update_sensor_telemetry(uint32_t now_us) {
    if (!g_motor_driver_ready) return;

    const int32_t raw_e1 = g_driver.getEncoder(E1);
    const int32_t raw_e2 = g_driver.getEncoder(E2);

    Vec3f gyro{};
    const bool gyro_sample_valid = g_imu_ready && g_imu.readGyro(gyro);
    const float gyro_z_sensor_radps = gyro.z * kDegToRad;
    const float dt = g_last_sensor_us == 0
                         ? 0.0f
                         : static_cast<float>(now_us - g_last_sensor_us) / 1000000.0f;
    g_last_sensor_us = now_us;

    g_odometry.update_from_ticks(raw_e1, raw_e2, gyro_z_sensor_radps, dt,
                                 gyro_sample_valid);
}

void print_status(StopReason reason) {
    const OdometryTelemetry& odom = g_odometry.telemetry();
    const float battery = g_motor_driver_ready ? g_driver.battery() : 0.0f;

    Serial.printf(
        "[status] state=%s stop=%s drive_cal=%s odom=%s ps4=%s battery=%.1fV\n",
        runtime_state_name(g_runtime_state), stop_reason_name(reason),
        g_drive_calibration_valid ? "ready" : "locked",
        odometry_status_name(odom.status),
        g_ps4.isConnected() ? "connected" : "disconnected", battery);
    Serial.printf(
        "[teleop] dir=%s translation=%.3f m/s cmd=(%+.3f,%+.3f,%+.3f) "
        "duty=(%+.3f,%+.3f,%+.3f,%+.3f)\n",
        Ps4Mapper::direction_name(g_last_teleop.direction),
        g_last_teleop.translation_speed_mps, g_last_teleop.twist.vx,
        g_last_teleop.twist.vy, g_last_teleop.twist.wz,
        g_motors.get_commanded_duty(0), g_motors.get_commanded_duty(1),
        g_motors.get_commanded_duty(2), g_motors.get_commanded_duty(3));
    Serial.printf(
        "[sensors] E1 raw=%ld delta=%lld v=%.4f m/s | E2 raw=%ld delta=%lld "
        "v=%.4f m/s | gyro_z sensor=%+.5f canonical=%+.5f rad/s valid=%s\n",
        static_cast<long>(odom.raw_e1_ticks),
        static_cast<long long>(odom.raw_delta_e1_ticks), odom.rear_left_velocity_mps,
        static_cast<long>(odom.raw_e2_ticks),
        static_cast<long long>(odom.raw_delta_e2_ticks), odom.rear_right_velocity_mps,
        odom.gyro_z_sensor_radps, odom.gyro_z_radps,
        odom.gyro_sample_valid ? "yes" : "no");
    if (odom.valid) {
        Serial.printf("[odom] vx=%+.4f vy=%+.4f wz=%+.4f | pose=(%+.4f,%+.4f,%+.4f)\n",
                      odom.body_velocity.vx, odom.body_velocity.vy,
                      odom.body_velocity.wz, odom.pose.x, odom.pose.y,
                      odom.pose.theta);
    } else {
        Serial.println("[odom] invalid/not-ready; no pose is reported as valid");
    }
}

#if defined(ORC_DIAGNOSTIC_ONLY)

void print_diagnostic_help() {
    Serial.println("Diagnostic commands (never drive motors):");
    Serial.println("  HELP                  this help");
    Serial.println("  STATUS                raw ticks, deltas, gyro and calibration state");
    Serial.println("  RESET_ENCODERS        zero Motor Driver V2 E1/E2 counters");
    Serial.println("  BASELINE              accept current E1/E2 as odometry baseline");
    Serial.println("  GYRO_BIAS             sample 100 stationary gyro-z readings");
    Serial.println("Bias/polarity results are suggestions only; nothing is written to source.");
}

bool read_raw_encoder_pair(int32_t& e1, int32_t& e2) {
    if (!g_motor_driver_ready) {
        Serial.println("Motor Driver V2 unavailable; encoder read skipped.");
        return false;
    }
    e1 = g_driver.getEncoder(E1);
    e2 = g_driver.getEncoder(E2);
    return true;
}

void reset_encoder_counters() {
    g_motors.stop_all();
    g_driver.resetEncoder(E1 | E2);
    delay(10);
    int32_t e1 = 0;
    int32_t e2 = 0;
    if (read_raw_encoder_pair(e1, e2)) {
        g_odometry.reset_tick_baseline(e1, e2);
        g_last_sensor_us = micros();
        Serial.printf("Encoder counters reset; baseline E1=%ld E2=%ld\n",
                      static_cast<long>(e1), static_cast<long>(e2));
    }
}

void accept_encoder_baseline() {
    int32_t e1 = 0;
    int32_t e2 = 0;
    if (read_raw_encoder_pair(e1, e2)) {
        g_odometry.reset_tick_baseline(e1, e2);
        g_last_sensor_us = micros();
        Serial.printf("Baseline accepted: E1=%ld E2=%ld\n",
                      static_cast<long>(e1), static_cast<long>(e2));
    }
}

void sample_gyro_bias() {
    if (!g_imu_ready) {
        Serial.println("MPU6050 unavailable; gyro calibration skipped.");
        return;
    }

    double sum = 0.0;
    double sum_squared = 0.0;
    int valid_samples = 0;
    for (int i = 0; i < kGyroCalibrationSamples; ++i) {
        Vec3f gyro{};
        if (g_imu.readGyro(gyro)) {
            const double z_radps = static_cast<double>(gyro.z) * kDegToRad;
            sum += z_radps;
            sum_squared += z_radps * z_radps;
            ++valid_samples;
        }
        delay(10);
    }

    if (valid_samples == 0) {
        Serial.println("No valid gyro samples; no bias suggestion available.");
        return;
    }
    const double mean = sum / valid_samples;
    const double variance = std::fmax(
        0.0, sum_squared / valid_samples - mean * mean);
    Serial.printf("Suggested sensor-frame gyro_z_bias_radps=%.8f (%.5f dps), "
                  "stddev=%.5f dps from %d/%d samples\n",
                  mean, mean / kDegToRad, std::sqrt(variance) / kDegToRad,
                  valid_samples, kGyroCalibrationSamples);
    Serial.println("Do not copy this value until the chassis was stationary and the axis was verified.");
}

void process_diagnostic_serial() {
    if (!Serial.available()) return;
    String command = Serial.readStringUntil('\n');
    command.trim();
    command.toUpperCase();

    if (command == "HELP") {
        print_diagnostic_help();
    } else if (command == "STATUS") {
        print_status(StopReason::kDiagnosticMode);
    } else if (command == "RESET_ENCODERS" || command == "RESET") {
        reset_encoder_counters();
    } else if (command == "BASELINE") {
        accept_encoder_baseline();
    } else if (command == "GYRO_BIAS" || command == "CAL_GYRO") {
        sample_gyro_bias();
    } else if (command.length() != 0) {
        Serial.println("Unknown command; type HELP.");
    }
}

#endif  // ORC_DIAGNOSTIC_ONLY

}  // namespace

void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("\n=== ORC PlatformIO hardware-ready runtime ===");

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
    Serial.printf("Drive calibration: %s\n",
                  g_drive_calibration_valid ? "ready" : "LOCKED: measured values missing");
    Serial.printf("Odometry calibration: %s\n",
                  g_odometry.calibration_valid() ? "ready" : "not ready: measure geometry, polarities and gyro bias");

    if (!g_drive_calibration_valid) {
        Serial.println("SAFETY: all drive motors remain disabled until vehicle_measurements.h contains real measurements.");
    }

#if defined(ORC_DIAGNOSTIC_ONLY)
    g_motors.stop_all();
    print_diagnostic_help();
#endif

    g_next_tick_us = micros();
}

void loop() {
    const uint32_t now_us = micros();
    if (static_cast<int32_t>(now_us - g_next_tick_us) < 0) return;
    g_next_tick_us += 1000000u / orc_profile::kControlLoopFrequencyHz;

    update_sensor_telemetry(now_us);

    StopReason reason = StopReason::kNeverCommanded;
    bool gamepad_live = false;
    bool active_command = false;

#if defined(ORC_DIAGNOSTIC_ONLY)
    process_diagnostic_serial();
    g_motors.stop_all();
    reason = StopReason::kDiagnosticMode;
#else
    gamepad_live = g_gamepad.update();
    g_loop.set_agent_connected(gamepad_live && g_motor_driver_ready);
    if (gamepad_live) {
        // Gamepad::update() still decodes the full PS4 state, including the
        // D-pad and buttons, for future features.  Teleop wheel motion uses
        // only the three stick axes below.
        const GamepadState& state = g_gamepad.state();
        g_last_teleop = g_ps4_mapper.map_with_details(
            state.leftX, state.leftY, state.rightX);
        active_command = active_teleop_command(g_last_teleop.twist);
        g_loop.on_command(g_last_teleop.twist, now_us);
    }
    reason = g_loop.update(now_us);
#endif

    g_runtime_state = g_runtime_state_machine.update(
#if defined(ORC_DIAGNOSTIC_ONLY)
        true,
#else
        false,
#endif
        g_drive_calibration_valid, gamepad_live && g_motor_driver_ready,
        active_command && reason == StopReason::kNone);

    if (now_us - g_last_status_us >= 1000000u) {
        g_last_status_us = now_us;
        print_status(reason);
    }
}

#endif  // ARDUINO
