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

#include <cstdint>
#include <cmath>

// ============================================================================
// Hardware Abstraction Interfaces
// ============================================================================
//
// WHY? Each interface decouples the control algorithm (main.cpp, lib/pid, etc.)
// from concrete hardware implementations. The firmware can run on:
//   1. ESP32-S3 (real board): Esp32Motors, PcntEncoders, I2cImu
//   2. Linux host (unit tests): FakeMotors, FakeEncoders, FakeImu
//   3. Simulated WSL: same fakes as #2, with fake clock
//
// This lets mecanum kinematics and PID tuning happen on the laptop before
// touching a board. Test suite exercises 100% of control code.

// ============================================================================
// Motor Control Interface
// ============================================================================

class IMotors {
public:
    virtual ~IMotors() = default;

    // Set velocity for motor i (0-3).
    // duty: [-1.0, 1.0] where 1.0 = full forward, -1.0 = full reverse, 0 = stop.
    // Implementation may apply deadband, saturation, and update PWM immediately.
    // Returns false when the hardware command was not acknowledged.
    virtual bool set_velocity(int motor_id, float duty) = 0;

    // Read back most recent commanded duty (for diagnostics).
    virtual float get_commanded_duty(int motor_id) const = 0;

    // Stop the four wheel motors immediately (failsafe).
    // Returns false when the hardware did not acknowledge the stop command.
    virtual bool stop_all() = 0;
};

// Independent M3 conveyor output. It deliberately does not share the wheel
// command contract so a drivetrain calibration lock cannot disable it.
class IConveyor {
public:
    virtual ~IConveyor() = default;

    // Set signed speed in percent, clamped to [-100, 100].
    virtual bool set_percent(int percent) = 0;
    virtual bool stop() = 0;
    virtual int get_commanded_percent() const = 0;
};

// ============================================================================
// Encoder Interface
// ============================================================================

class IEncoders {
public:
    virtual ~IEncoders() = default;

    // Read cumulative tick count for encoder i.
    // Increments on every rising edge of quadrature A (or implements velocity filtering).
    // Must handle wrap-around and bi-directional rotation (can be negative).
    virtual int32_t get_ticks(int encoder_id) = 0;

    // Reset tick counter to zero.
    virtual void reset_ticks(int encoder_id) = 0;

    // Read raw counts in this sample interval (called at fixed dt).
    // Useful for velocity estimation if not done in hardware counter.
    virtual int32_t get_delta_ticks(int encoder_id) = 0;
};

// ============================================================================
// IMU Interface (6-axis: gyro + accel)
// ============================================================================

struct ImuData {
    // Accelerometer [m/s²]
    float accel_x, accel_y, accel_z;

    // Gyroscope [rad/s] (note: not deg/s)
    float gyro_x, gyro_y, gyro_z;

    // Temperature [°C] (not critical, for compensation)
    float temperature;

    // Timestamp [s] when this sample was captured (wall clock or monotonic)
    float timestamp;
};

class IImu {
public:
    virtual ~IImu() = default;

    // Read latest IMU sample (blocking or non-blocking, implementation-dependent).
    virtual ImuData read() = 0;

    // Non-blocking: return true if new sample available.
    virtual bool has_sample() = 0;

    // Initialize IMU (verify connection, apply calibration).
    // Returns true if successful.
    virtual bool initialize() = 0;
};

// ============================================================================
// LiDAR Parser Interface (for LD19/LD06)
// ============================================================================

struct LidarPoint {
    float range;    // [m]
    float angle;    // [rad] in frame [0, 2π]
    uint8_t quality;  // confidence 0-15
};

struct LidarScan {
    static constexpr int MAX_POINTS = 12;  // LD19 yields 12 points per frame
    LidarPoint points[MAX_POINTS];
    int num_points;
    float timestamp;  // [s]
};

class ILidar {
public:
    virtual ~ILidar() = default;

    // Feed one byte to the parser state machine.
    // If a complete frame is decoded, returns true and fills scan.
    virtual bool feed_byte(uint8_t byte, LidarScan& out_scan) = 0;

    // Optional: reset parser (e.g., if connection drops).
    virtual void reset() = 0;
};

// ============================================================================
// Fake Implementations (for testing on host machine)
// ============================================================================

class FakeMotors : public IMotors {
public:
    bool set_velocity(int motor_id, float duty) override {
        if (motor_id >= 0 && motor_id < 4) {
            commanded_duty_[motor_id] = duty;
        }
        return true;
    }

    float get_commanded_duty(int motor_id) const override {
        if (motor_id >= 0 && motor_id < 4) {
            return commanded_duty_[motor_id];
        }
        return 0.0f;
    }

    bool stop_all() override {
        for (int i = 0; i < 4; i++) {
            commanded_duty_[i] = 0.0f;
        }
        return true;
    }

private:
    float commanded_duty_[4] = {0.0f, 0.0f, 0.0f, 0.0f};
};

class FakeEncoders : public IEncoders {
public:
    void set_fake_ticks(int encoder_id, int32_t ticks) {
        if (encoder_id >= 0 && encoder_id < 2) {
            ticks_[encoder_id] = ticks;
        }
    }

    int32_t get_ticks(int encoder_id) override {
        if (encoder_id >= 0 && encoder_id < 2) {
            return ticks_[encoder_id];
        }
        return 0;
    }

    void reset_ticks(int encoder_id) override {
        if (encoder_id >= 0 && encoder_id < 2) {
            ticks_[encoder_id] = 0;
            prev_ticks_[encoder_id] = 0;
        }
    }

    int32_t get_delta_ticks(int encoder_id) override {
        if (encoder_id >= 0 && encoder_id < 2) {
            int32_t delta = ticks_[encoder_id] - prev_ticks_[encoder_id];
            prev_ticks_[encoder_id] = ticks_[encoder_id];
            return delta;
        }
        return 0;
    }

private:
    int32_t ticks_[2] = {0, 0};
    int32_t prev_ticks_[2] = {0, 0};
};

class FakeImu : public IImu {
public:
    void set_fake_data(const ImuData& data) { last_data_ = data; }

    ImuData read() override {
        has_new_sample_ = false;
        return last_data_;
    }

    bool has_sample() override {
        return has_new_sample_;
    }

    bool initialize() override {
        has_new_sample_ = true;
        return true;
    }

private:
    ImuData last_data_ = {0, 0, 0, 0, 0, 0, 0, 0};
    bool has_new_sample_ = false;
};

class FakeLidar : public ILidar {
public:
    // Simple frame: 0x54 0x2C [12 points] CRC8
    // Points are 2 bytes each: [angle_lsb | range_lsb]
    // This is a STUB; real parsing is in lib/ld19.
    bool feed_byte(uint8_t byte, LidarScan& out_scan) override {
        (void)byte;
        (void)out_scan;
        return false;  // Not implemented in fake for now
    }

    void reset() override {}
};
