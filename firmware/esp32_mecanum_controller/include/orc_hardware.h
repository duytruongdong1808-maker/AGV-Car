#pragma once

#ifdef ARDUINO

#include <Arduino.h>
#include <Wire.h>

#include "OhStemRobotics.h"
#include "control_loop/control_loop.h"
#include "hardware_map.h"
#include "interfaces.h"
#include "control_loop/runtime_policy.h"
#include "control_loop/ps4_link.h"

struct OrcHardwareStatus {
    bool motor_driver_ready = false;
    bool motor_driver_io_ok = false;
    bool ps4_receiver_ready = false;
    bool ps4_connected = false;
    uint8_t ps4_packet_bytes = 0;
    uint8_t ps4_status_byte = 0;
    bool imu_ready = false;
    bool imu_sample_valid = false;
};

struct OrcHardwareSample {
    bool gamepad_live = false;
    ohstem::robotics::GamepadState gamepad{};

    bool encoder_sample_valid = false;
    int32_t raw_e1_ticks = 0;
    int32_t raw_e2_ticks = 0;

    bool gyro_sample_valid = false;
    float gyro_z_sensor_radps = 0.0f;
};

class OrcHardware {
public:
    explicit OrcHardware(TwoWire& wire = Wire);

    void begin(uint32_t now_us);
    OrcHardwareSample poll(uint32_t now_us);

    IMotors& motors() { return motors_; }
    const OrcHardwareStatus& status() const { return status_; }

    void stop_all();
    bool reset_encoders();
    bool read_encoder_pair(int32_t& e1, int32_t& e2);
    bool read_gyro_z_sensor_radps(float& gyro_z_sensor_radps);
    float battery_voltage();

private:
    class MotorAdapter final : public IMotors {
    public:
        explicit MotorAdapter(ohstem::robotics::MotorDriverV2& driver)
            : driver_(driver) {}

        void set_velocity(int motor_id, float duty) override;
        float get_commanded_duty(int motor_id) const override;
        void stop_all() override;

    private:
        ohstem::robotics::MotorDriverV2& driver_;
        float duty_[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    };

    static constexpr uint32_t kReconnectBackoffUs = 1000000;
    static constexpr uint8_t kMaxImuReadFailures = 3;

    void service_reconnects(uint32_t now_us);
    void try_motor_driver(uint32_t now_us);
    void try_ps4(uint32_t now_us);
    void try_imu(uint32_t now_us);
    void mark_motor_driver_lost(uint32_t now_us);
    void mark_ps4_lost(uint32_t now_us);
    void mark_imu_lost(uint32_t now_us);

    TwoWire* wire_;
    ohstem::robotics::MotorDriverV2 driver_;
    MotorAdapter motors_;
    ohstem::robotics::PS4GamepadReceiver ps4_receiver_;
    ohstem::robotics::Gamepad gamepad_;
    ohstem::robotics::MPU6050Sensor imu_;

    OrcHardwareStatus status_{};
    ReconnectBackoff motor_retry_{kReconnectBackoffUs};
    ReconnectBackoff ps4_retry_{kReconnectBackoffUs};
    ReconnectBackoff imu_retry_{kReconnectBackoffUs};
    Ps4PacketFreshness ps4_freshness_;
    uint8_t imu_read_failures_ = 0;
};

#endif  // ARDUINO
