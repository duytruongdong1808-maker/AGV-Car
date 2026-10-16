#pragma once

#ifdef ARDUINO

#include <Arduino.h>
#include <Wire.h>

#include "OhStemRobotics.h"
#include "control_loop/control_loop.h"
#include "hardware_map.h"
#include "local_motor_pwm.h"
#include "interfaces.h"
#include "motor_command_adapter.h"
#include "control_loop/runtime_policy.h"
#include "control_loop/ps4_link.h"
#include "runtime_sample.h"
#include "sensors/mpu6050_poller.h"

class OrcHardware {
public:
    explicit OrcHardware(TwoWire& wire = Wire);

    void begin(uint32_t now_us);
    OrcHardwareSample poll(uint32_t now_us);

    IMotors& motors() { return motors_; }
    IConveyor& conveyor() { return motors_; }
    LocalMotorPwm& local_pwm() { return local_pwm_; }
    const OrcHardwareStatus& status() const { return status_; }

    bool stop_all();
    bool set_lidar_bus_active(bool active, bool force = false);
    bool lidar_bus_active() const { return lidar_bus_active_; }
    bool lidar_bus_ok() const { return lidar_bus_ok_; }
    void report_motor_io_failure(uint32_t now_us);
    bool motor_io_faulted() const { return motors_.io_faulted(); }
    bool reset_encoders();
    bool read_encoder_pair(int32_t& e1, int32_t& e2);
    bool read_gyro_z_sensor_radps(float& gyro_z_sensor_radps);
    float battery_voltage();

private:
    static constexpr uint32_t kReconnectBackoffUs = 1000000;
    static constexpr uint8_t kMaxImuReadFailures = 3;

    void service_reconnects(uint32_t now_us);
    void try_motor_driver(uint32_t now_us);
    void try_ps4(uint32_t now_us);
    void try_imu(uint32_t now_us);
    void mark_motor_driver_lost(uint32_t now_us, bool attempt_stop);
    void mark_ps4_lost(uint32_t now_us);
    void mark_imu_lost(uint32_t now_us);

    TwoWire* wire_;
    LocalMotorPwm local_pwm_;
    ohstem::robotics::MotorDriverV2 driver_;
    MotorCommandAdapter<ohstem::robotics::MotorDriverV2> motors_;
    ohstem::robotics::PS4GamepadReceiver ps4_receiver_;
    ohstem::robotics::Gamepad gamepad_;
    Mpu6050Poller<TwoWire> imu_;

    OrcHardwareStatus status_{};
    ReconnectBackoff motor_retry_{kReconnectBackoffUs};
    ReconnectBackoff ps4_retry_{kReconnectBackoffUs};
    Ps4PacketFreshness ps4_freshness_;
    uint8_t imu_read_failures_ = 0;
    uint32_t last_battery_us_ = 0;
    float battery_v_ = 0.0f;
    bool lidar_bus_active_ = false, lidar_bus_ok_ = false;
    uint32_t lidar_bus_attempt_us_ = 0;
};

#endif  // ARDUINO
