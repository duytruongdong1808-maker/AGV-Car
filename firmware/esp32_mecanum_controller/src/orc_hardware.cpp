#ifdef ARDUINO

#include "orc_hardware.h"

using namespace ohstem::robotics;

OrcHardware::OrcHardware(TwoWire& wire)
    : wire_(&wire),
      driver_(wire, orc_profile::kMotorDriverAddress,
              orc_profile::kM3In1Pin, orc_profile::kM3In2Pin,
              orc_profile::kM4In1Pin, orc_profile::kM4In2Pin),
      motors_(driver_),
      ps4_receiver_(wire, orc_profile::kPs4ReceiverAddress),
      gamepad_(&ps4_receiver_),
      imu_(wire) {}

void OrcHardware::begin(uint32_t now_us) {
    local_pwm_.begin();
    driver_.setLocalMotorWriter(LocalMotorPwm::write_driver, &local_pwm_);
    wire_->begin(orc_profile::kI2cSdaPin, orc_profile::kI2cSclPin,
                 orc_profile::kI2cFrequencyHz);
    // A 30-byte PS4 packet needs about 2.8 ms at 100 kHz. Leave margin
    // while bounding each transaction; the complete 20 ms cycle is checked too.
    wire_->setTimeOut(5);
    status_ = {};
    motor_retry_.reset();
    ps4_retry_.reset();
    ps4_freshness_.reset();
    imu_.reset();
    try_motor_driver(now_us);
    try_ps4(now_us);
    try_imu(now_us);
}

void OrcHardware::service_reconnects(uint32_t now_us) {
    if (!status_.motor_driver_ready) try_motor_driver(now_us);
    if (!status_.ps4_receiver_ready) try_ps4(now_us);
    if (!status_.imu_ready) try_imu(now_us);
}

void OrcHardware::try_motor_driver(uint32_t now_us) {
    if (!motor_retry_.due(now_us)) return;
    motors_.stop_all();
    motors_.stop();
    status_.motor_driver_ready = driver_.begin();
    status_.motor_driver_io_ok = status_.motor_driver_ready &&
                                 driver_.communicationOk();
    if (status_.motor_driver_ready && status_.motor_driver_io_ok) {
        lidar_bus_active_ = false;  // driver.begin() confirmed stop(ALL).
        lidar_bus_ok_ = true;
        motors_.clear_io_fault();
        motor_retry_.reset();
    } else {
        status_.motor_driver_ready = false;
        status_.motor_driver_io_ok = false;
        motors_.latch_io_fault();
        motor_retry_.schedule(now_us);
    }
}

void OrcHardware::try_ps4(uint32_t now_us) {
    if (!ps4_retry_.due(now_us)) return;
    const bool present = ps4_receiver_.begin();
    status_.ps4_receiver_ready = present;
    status_.ps4_connected = false;
    status_.ps4_packet_bytes = 0;
    status_.ps4_status_byte = 0;
    ps4_freshness_.reset();
    gamepad_.attachReceiver(present ? &ps4_receiver_ : nullptr);
    if (present) {
        ps4_retry_.reset();
    } else {
        ps4_retry_.schedule(now_us);
    }
}

void OrcHardware::try_imu(uint32_t now_us) {
    status_.imu_ready = imu_.service(now_us);
    status_.imu_sample_valid = false;
    imu_read_failures_ = 0;
}

void OrcHardware::mark_motor_driver_lost(uint32_t now_us, bool attempt_stop) {
    const bool was_ready = status_.motor_driver_ready || status_.motor_driver_io_ok;
    status_.motor_driver_ready = false;
    status_.motor_driver_io_ok = false;
    motors_.latch_io_fault();
    if (attempt_stop) {
        motors_.stop_all();
        motors_.stop();
    }
    if (was_ready) motor_retry_.schedule(now_us);
}

void OrcHardware::mark_ps4_lost(uint32_t now_us) {
    status_.ps4_receiver_ready = false;
    status_.ps4_connected = false;
    status_.ps4_packet_bytes = 0;
    status_.ps4_status_byte = 0;
    ps4_freshness_.reset();
    gamepad_.attachReceiver(nullptr);
    ps4_retry_.schedule(now_us);
}

void OrcHardware::mark_imu_lost(uint32_t now_us) {
    status_.imu_ready = false;
    status_.imu_sample_valid = false;
    imu_read_failures_ = 0;
    imu_.lost(now_us);
}

OrcHardwareSample OrcHardware::poll(uint32_t now_us) {
    service_reconnects(now_us);
    OrcHardwareSample sample;

    if (status_.motor_driver_ready) {
        sample.encoder_sample_valid = read_encoder_pair(
            sample.raw_e1_ticks, sample.raw_e2_ticks);
        sample.encoder_sample_us = micros();
        if (!sample.encoder_sample_valid) {
            mark_motor_driver_lost(now_us, true);
        }
    }

    if (status_.ps4_receiver_ready) {
        const bool packet_valid = gamepad_.update();
        status_.ps4_receiver_ready = ps4_receiver_.isReceiverPresent();
        status_.ps4_packet_bytes = ps4_receiver_.lastReadCount();
        status_.ps4_status_byte = ps4_receiver_.rawStatus();
        if (packet_valid && ps4_receiver_.isConnected()) {
            ps4_freshness_.mark_packet(micros());
        }
        if (!status_.ps4_receiver_ready) {
            mark_ps4_lost(now_us);
        }
    }

    sample.gamepad_live = ps4_freshness_.live(micros());
    sample.gamepad_connected = status_.ps4_receiver_ready &&
                               ps4_receiver_.isConnected();
    sample.gamepad_packet_us = ps4_freshness_.last_packet_us();
    status_.ps4_connected = sample.gamepad_live;
    if (sample.gamepad_live) {
        const GamepadState& pad = gamepad_.state();
        sample.gamepad = {pad.leftX, pad.leftY, pad.rightX,
                         pad.leftTriggerAnalog, pad.rightTriggerAnalog,
                         pad.circle};
    }

    if (status_.imu_ready) {
        sample.gyro_sample_valid = read_gyro_z_sensor_radps(
            sample.gyro_z_sensor_radps);
    }

    const uint32_t sampled_us = micros();
    if (status_.motor_driver_ready && sampled_us - last_battery_us_ >= 1000000u) {
        last_battery_us_ = sampled_us;
        battery_voltage();
    }
    sample.battery_v = battery_v_;

    return sample;
}

bool OrcHardware::stop_all() {
    // M4 is independent of wheel stops, but belongs to every full hardware stop.
    local_pwm_.emergency_stop();
    const bool wheels_stopped = motors_.stop_all();
    const bool conveyor_stopped = motors_.stop();
    const bool lidar_stopped = set_lidar_bus_active(false, true);
    const bool stopped = wheels_stopped && conveyor_stopped && lidar_stopped;
    if (!stopped) mark_motor_driver_lost(micros(), false);
    return stopped;
}

bool OrcHardware::set_lidar_bus_active(bool active, bool force) {
    const uint32_t now = micros();
    if (active && (!status_.motor_driver_ready || !status_.motor_driver_io_ok)) return false;
    if (!force && !active) {
        if (!lidar_bus_active_ && lidar_bus_ok_) return true;
        // Repeated watchdog stops must not flood I2C after a failed STOP.
        if (!lidar_bus_ok_ && now - lidar_bus_attempt_us_ < kReconnectBackoffUs) return false;
    }
    lidar_bus_attempt_us_ = now;
    lidar_bus_ok_ = driver_.setM4BusActive(active);
    if (lidar_bus_ok_) lidar_bus_active_ = active;
    else mark_motor_driver_lost(now, false);
    return lidar_bus_ok_;
}

void OrcHardware::report_motor_io_failure(uint32_t now_us) {
    mark_motor_driver_lost(now_us, false);
}

bool OrcHardware::reset_encoders() {
    if (!status_.motor_driver_ready) return false;
    driver_.resetEncoder(E1 | E2);
    return driver_.communicationOk();
}

bool OrcHardware::read_encoder_pair(int32_t& e1, int32_t& e2) {
    if (!status_.motor_driver_ready) return false;
    e1 = driver_.getEncoder(E1);
    if (!driver_.communicationOk()) {
        status_.motor_driver_io_ok = false;
        return false;
    }
    e2 = driver_.getEncoder(E2);
    status_.motor_driver_io_ok = driver_.communicationOk();
    return status_.motor_driver_io_ok;
}

bool OrcHardware::read_gyro_z_sensor_radps(float& gyro_z_sensor_radps) {
    if (!status_.imu_ready) return false;
    if (!imu_.read_gyro_z(gyro_z_sensor_radps)) {
        status_.imu_sample_valid = false;
        if (++imu_read_failures_ >= kMaxImuReadFailures) {
            mark_imu_lost(micros());
        }
        return false;
    }
    imu_read_failures_ = 0;
    status_.imu_sample_valid = true;
    return true;
}

float OrcHardware::battery_voltage() {
    if (!status_.motor_driver_ready) return battery_v_ = 0.0f;
    const float value = driver_.battery();
    status_.motor_driver_io_ok = driver_.communicationOk();
    battery_v_ = status_.motor_driver_io_ok ? value : 0.0f;
    if (!status_.motor_driver_io_ok) mark_motor_driver_lost(micros(), true);
    return battery_v_;
}

#endif  // ARDUINO
