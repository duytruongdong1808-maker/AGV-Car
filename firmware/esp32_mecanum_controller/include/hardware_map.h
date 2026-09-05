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

#pragma once

// ============================================================================
// HARDWARE FIREWALL: Single source for all unverified constants
// ============================================================================
//
// WHY HERE? All undetermined board pinouts, chip addresses, sensor gains, and
// tuning constants go in ONE file. This makes it impossible to accidentally
// use a stale placeholder in a buried #define elsewhere.
//
// EACH ENTRY FORMAT: Three things must be documented:
//   1. Unit (V, Hz, mm, ticks/rev, etc.)
//   2. Why unknown (hardware spec not found, chip datasheet incomplete, etc.)
//   3. How to measure during hardware bringup (see Phase 3 checklist)
//
// SENTINEL VALUES: Zero (0.0f, 0) marks "not measured yet" and intentionally
// triggers a guard in main.cpp to refuse motor commands until filled.
//
// GIT HISTORY: Every commit touching this file (except typos) is a MEASUREMENT
// session. Cross-reference Phase 3 testing notes.

// ============================================================================
// GPIO PINS - ORC Control Hub (ESP32-S3)
// ============================================================================

// Motor pins: ORC board has 10 DC/servo ports. Mecanum = 4x DC motors.
// But ORC's pinout document is NOT publicly available. Estimate from:
//   - Typical ESP32 board layout (PWM on GPIO 0-15 GPIO 37-39 parallel, 8-17 sense)
//   - ORC K2 reference GitHub issues
// CAN ONLY VERIFY ON HARDWARE: Phase 3 plug in motor to port 0, sweep PWM, watch response
//
// Example assumption (WRONG): ORC motor port 0 = GPIO 8 (PWM) + GPIO 9 (direction)
// This WILL be different. No guessing in firmware.

// Motor 0 (Front-Left): PWM and direction pins
// [Sentinel: 255 = invalid pin, will fail compilation if not replaced]
constexpr int MOTOR_0_PWM_PIN = 255;     // Unknown, Phase 3: check physical port label
constexpr int MOTOR_0_DIR_PIN = 255;

// Motor 1 (Front-Right)
constexpr int MOTOR_1_PWM_PIN = 255;
constexpr int MOTOR_1_DIR_PIN = 255;

// Motor 2 (Rear-Left)
constexpr int MOTOR_2_PWM_PIN = 255;
constexpr int MOTOR_2_DIR_PIN = 255;

// Motor 3 (Rear-Right)
constexpr int MOTOR_3_PWM_PIN = 255;
constexpr int MOTOR_3_DIR_PIN = 255;

// Encoder pins: Only motors 0 and 1 have encoders (2 and 3 are open-loop).
// PCNT (pulse counter) in ESP32-S3 has 4 units; we use 2 (one per encoder).

// Motor 0 encoder (quadrature)
// Phase 3: Spin wheel and read PCNT counter, note polarity and offset.
constexpr int ENCODER_0_A_PIN = 255;     // Quadrature A (rising edges)
constexpr int ENCODER_0_B_PIN = 255;     // Quadrature B (direction)
constexpr int PCNT_UNIT_0 = 0;           // ESP32-S3 PCNT unit 0

// Motor 1 encoder (quadrature)
constexpr int ENCODER_1_A_PIN = 255;
constexpr int ENCODER_1_B_PIN = 255;
constexpr int PCNT_UNIT_1 = 1;           // ESP32-S3 PCNT unit 1

// I2C: IMU (MPU-6050 or similar) is likely on ORC's I2C (SDA=GPIO 48, SCL=GPIO 47)
// Needs verification: Phase 3 i2cdetect after soldering IMU.
constexpr int IMU_I2C_SDA_PIN = 48;      // Educated guess from ORC schematics leak
constexpr int IMU_I2C_SCL_PIN = 47;
constexpr int IMU_I2C_ADDR = 0x68;       // MPU-6050 default I2C address
constexpr int IMU_I2C_FREQ = 400000;     // 400 kHz I2C clock

// UART: LiDAR LD19/LD06 runs 230400 8N1 over TTL UART.
// Likely on UART1 or UART2; pinout TBD from ORC manual.
// Phase 3: connect LiDAR to Grove port (if available), measure pins.
constexpr int LIDAR_UART_NUM = 1;        // ESP32-S3 UART instance (0=USB, 1=RX/TX, 2=alt)
constexpr int LIDAR_UART_RX_PIN = 255;   // Sentinel
constexpr int LIDAR_UART_TX_PIN = 255;   // Sentinel (driver -> LiDAR)
constexpr int LIDAR_UART_BAUD = 230400;

// ============================================================================
// MOTOR & DRIVETRAIN
// ============================================================================

// LEDC PWM: ESP32-S3 has 16 channels across 2 timers. Channel assignment TBD.
// Phase 3: verify no resource conflicts (PCNT, UART use same clock domain).
constexpr int LEDC_PWM_CHANNEL_0 = 0;    // Channel for motor 0 PWM
constexpr int LEDC_PWM_CHANNEL_1 = 1;
constexpr int LEDC_PWM_CHANNEL_2 = 2;
constexpr int LEDC_PWM_CHANNEL_3 = 3;
constexpr int LEDC_TIMER_FREQ = 20000;   // 20 kHz switching (ultrasonic, quiet)
constexpr int LEDC_PWM_RESOLUTION = 10;  // 10-bit = 0-1023 duty cycle

// Motor voltage: ORC K2 kit ships 2S LiPo (8.4V nominal, 7.0V min, 8.4V max).
// PWM duty saturates output voltage, so duty 100% != battery voltage (there's
// terminal resistance and MOSFET Rds(on) loss). Need lab measurement or assume ~0.9x.
// Phase 3: load motor to rated current, measure output voltage, divide by battery.
constexpr float MOTOR_VOLTAGE_MIN_V = 0.0f;      // [V] CẦN ĐO
constexpr float MOTOR_VOLTAGE_MAX_V = 0.0f;      // [V] CẦN ĐO (expect ~7.5 V)
constexpr float MOTOR_VOLTAGE_NOMINAL_V = 0.0f;  // [V] CẦN ĐO (expect ~8.0 V)

// Encoder resolution: OhStem kit includes 2x DC 6V "with encoder".
// Encoder type (hall-effect incremental?) not in official spec. Typical:
// 11 PPR * gearbox ratio, but OhStem does not publish this.
// Phase 3: rotate wheel 10 full turns by hand, count PCNT ticks, divide by 10.
// Result: ticks-per-wheel-revolution including gearbox.
constexpr float ENCODER_TICKS_PER_WHEEL_REV = 0.0f;  // [ticks/rev] CẦN ĐO

// Wheel radius: Mecanum wheels are 60 mm nominal. Effective radius (where rubber
// touches ground) differs from geometric radius due to roller contact geometry.
// Phase 3: measure wheel circumference, divide by 2π. Or from odometry calibration.
constexpr float WHEEL_RADIUS_M = 0.0f;  // [m] CẦN ĐO (nominal ~0.030 m, actual likely 0.025-0.032)

// Chassis geometry: ORC K2 frame size is not officially published. Kit shows
// mecanum wheels at corners, but actual axle spacing (wheel_base_x, wheel_base_y)
// depends on how you mount the aluminum extrusion frame.
// Phase 3: measure center-to-center distances: front axle to rear axle,
// left wheel center to right wheel center.
constexpr float CHASSIS_LENGTH_M = 0.0f;  // [m] CẦN ĐO (front-to-rear, expect ~0.25)
constexpr float CHASSIS_WIDTH_M = 0.0f;   // [m] CẦN ĐO (left-to-right, expect ~0.20)

// Wheel base components: sum = total in mecanum inverse kinematics.
// These are signed half-lengths. For a 0.25 x 0.20 chassis:
//   wheel_base_x = 0.125 m (half front-to-rear)
//   wheel_base_y = 0.100 m (half left-to-right)
// CẦN ĐO based on actual frame.
constexpr float WHEEL_BASE_X_M = 0.0f;  // [m] CẦN ĐO (half chassis_length)
constexpr float WHEEL_BASE_Y_M = 0.0f;  // [m] CẦN ĐO (half chassis_width)

// ============================================================================
// IMU (6-axis)
// ============================================================================

// MPU-6050 (or MPU-6500/MPU-9250 if available) gyro/accel calibration.
// Phase 3 (stationary, level): read 100 samples, compute mean = bias, std = noise.
// Gyro offset [deg/s]: expect ±5°/s drift on idle.
// Accel offset [m/s²]: expect ±0.5 m/s² on idle.
constexpr float GYRO_BIAS_X_DPS = 0.0f;  // [deg/s] CẦN ĐO (expect ±2)
constexpr float GYRO_BIAS_Y_DPS = 0.0f;
constexpr float GYRO_BIAS_Z_DPS = 0.0f;

constexpr float ACCEL_BIAS_X_MS2 = 0.0f;  // [m/s²] CẦN ĐO
constexpr float ACCEL_BIAS_Y_MS2 = 0.0f;
constexpr float ACCEL_BIAS_Z_MS2 = 0.0f;

// IMU scale factors (if not using MEMS defaults):
// Typically gyro ±250°/s → 131 LSB/(°/s), accel ±2g → 16384 LSB/g.
// If using ±500°/s or ±4g, scale changes. ORC may have set these.
// Phase 3: read MPU initialization code from ORC firmware, cross-check.
constexpr float GYRO_SCALE = 0.0f;  // [°/s per LSB] CẦN ĐO (typical 0.00763)
constexpr float ACCEL_SCALE = 0.0f; // [m/s² per LSB] CẦN ĐO (typical 0.000061)

// ============================================================================
// PID TUNING (Velocity loop)
// ============================================================================
//
// Three PID instances (motors 0, 1, 2 in open loop):
// - Motor 2 and 3 have no encoder, so they run open-loop (feedforward only).
// - Motors 0 and 1 have PID velocity control.
//
// Initial guess from similar 6V DC motors with encoders: Kp ~0.5, Ki ~0.2, Kd ~0.05.
// Phase 3: step response tuning (Ziegler-Nichols or manual loop closing).

constexpr float PID_KP = 0.0f;  // [V·s/rad] CẦN ĐO
constexpr float PID_KI = 0.0f;  // [V/rad] CẦN ĐO
constexpr float PID_KD = 0.0f;  // [V·s²/rad] CẦN ĐO

// PID output saturation: max PWM duty or max voltage. Set to ~90% to avoid hard saturation.
constexpr float PID_OUTPUT_MAX_PWM_DUTY = 0.9f;  // [0-1] dimensionless, safe default

// Integral windup guard: if error persists, Ki accumulator can grow unboundedly.
// Cap it at ~50% of max output to recover quickly when demand drops.
constexpr float PID_INTEGRAL_MAX_PWM_DUTY = 0.5f;

// ============================================================================
// DEADBAND & SATURATION
// ============================================================================

// Motor deadband: below this PWM duty, motor doesn't move (friction, cogging).
// Typical for small DC 6V motors: 15-25% duty. CẦN ĐO: ramp PWM until wheel turns.
constexpr float MOTOR_DEADBAND_DUTY = 0.0f;  // [0-1] CẦN ĐO (expect ~0.15-0.25)

// Encoder deadband: some sensors report spurious ticks on noise.
// Phase 3: observe idle encoder counts while motor is off, pick threshold.
constexpr float ENCODER_DEADBAND_TICKS = 0.0f;  // [ticks] CẦN ĐO (expect 0-5)

// ============================================================================
// CONTROL LOOP TIMING
// ============================================================================

// Main loop frequency: target 50 Hz for mecanum kinematics + odometry update.
// Micro-ROS agent may tick at 10-100 Hz; keep firmware loop fast to avoid jitter.
constexpr int CONTROL_LOOP_FREQ_HZ = 50;
constexpr float CONTROL_LOOP_DT_S = 1.0f / CONTROL_LOOP_FREQ_HZ;

// Failsafe timeout: if no /cmd_vel received in this window, stop all motors.
constexpr float FAILSAFE_TIMEOUT_S = 0.5f;  // [s] safe default

// ============================================================================
// VALIDATOR: Called at startup to reject firmware if sentinel values remain
// ============================================================================

// Returns true if all critical parameters are measured (no sentinels).
// If false, main.cpp logs which are missing and refuses motor commands.
inline bool hardware_map_is_valid() {
    // Motors
    if (MOTOR_0_PWM_PIN == 255 || MOTOR_1_PWM_PIN == 255 ||
        MOTOR_2_PWM_PIN == 255 || MOTOR_3_PWM_PIN == 255)
        return false;
    if (ENCODER_0_A_PIN == 255 || ENCODER_0_B_PIN == 255 ||
        ENCODER_1_A_PIN == 255 || ENCODER_1_B_PIN == 255)
        return false;

    // LiDAR (may be optional in early phase)
    // if (LIDAR_UART_RX_PIN == 255 || LIDAR_UART_TX_PIN == 255)
    //     return false;

    // Drivetrain geometry
    if (ENCODER_TICKS_PER_WHEEL_REV == 0.0f || WHEEL_RADIUS_M == 0.0f)
        return false;
    if (CHASSIS_LENGTH_M == 0.0f || CHASSIS_WIDTH_M == 0.0f)
        return false;
    if (WHEEL_BASE_X_M == 0.0f || WHEEL_BASE_Y_M == 0.0f)
        return false;

    // Motor & PID
    if (MOTOR_VOLTAGE_NOMINAL_V == 0.0f)
        return false;
    if (PID_KP == 0.0f || PID_KI == 0.0f || PID_KD == 0.0f)
        return false;

    return true;
}
