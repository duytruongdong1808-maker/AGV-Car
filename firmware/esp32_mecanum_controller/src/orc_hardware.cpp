#ifdef ARDUINO

#include "orc_hardware.h"

#include <cmath>

using namespace ohstem::robotics;

namespace {

constexpr float kDegToRad = 3.14159265358979323846f / 180.0f;

}  // namespace

void OrcHardware::MotorAdapter::set_velocity(int motor_id, float duty) {
    if (motor_id < 0 || motor_id >= 4) return;
    duty = std::fmax(-1.0f, std::fmin(1.0f, duty));
    duty_[motor_id] = duty;
    const int percent = static_cast<int>(std::lround(
        duty * 100.0f * orc_profile::kWheelDirection[motor_id]));
    driver_.setMotors(orc_profile::kWheelPorts[motor_id], percent);
}

float OrcHardware::MotorAdapter::get_commanded_duty(int motor_id) const {
    return motor_id >= 0 && motor_id < 4 ? duty_[motor_id] : 0.0f;
}

void OrcHardware::MotorAdapter::stop_all() {
    driver_.stop(orc_profile::kWheelPorts[0] | orc_profile::kWheelPorts[1] |
                 orc_profile::kWheelPorts[2] | orc_profile::kWheelPorts[3]);
    for (float& duty : duty_) duty = 0.0f;
}

OrcHardware::OrcHardware(TwoWire& wire)
    : wire_(&wire),
      driver_(wire, orc_profile::kMotorDriverAddress),
      motors_(driver_),
      ps4_receiver_(wire, orc_profile::kPs4ReceiverAddress),
      gamepad_(&ps4_receiver_),
      imu_(wire) {}

void OrcHardware::begin(uint32_t now_us) {
    wire_->begin(orc_profile::kI2cSdaPin, orc_profile::kI2cSclPin,
                 orc_profile::kI2cFrequencyHz);
    status_ = {};
    motor_retry_.reset();
    ps4_retry_.reset();
    ps4_freshness_.reset();
    imu_retry_.reset();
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
    status_.motor_driver_ready = driver_.begin();
    status_.motor_driver_io_ok = status_.motor_driver_ready &&
                                 driver_.communicationOk();
    if (status_.motor_driver_ready && status_.motor_driver_io_ok) {
        motor_retry_.reset();
    } else {
        status_.motor_driver_ready = false;
        status_.motor_driver_io_ok = false;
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
    if (!imu_retry_.due(now_us)) return;
    status_.imu_ready = imu_.begin();
    status_.imu_sample_valid = false;
    imu_read_failures_ = 0;
    if (status_.imu_ready) {
        imu_retry_.reset();
    } else {
        imu_retry_.schedule(now_us);
    }
}

void OrcHardware::mark_motor_driver_lost(uint32_t now_us) {
    status_.motor_driver_ready = false;
    status_.motor_driver_io_ok = false;
    motors_.stop_all();
    motor_retry_.schedule(now_us);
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
    imu_retry_.schedule(now_us);
}

OrcHardwareSample OrcHardware::poll(uint32_t now_us) {
    service_reconnects(now_us);
    OrcHardwareSample sample;

    if (status_.motor_driver_ready) {
        sample.encoder_sample_valid = read_encoder_pair(
            sample.raw_e1_ticks, sample.raw_e2_ticks);
        if (!sample.encoder_sample_valid) {
            mark_motor_driver_lost(now_us);
        }
    }

    if (status_.ps4_receiver_ready) {
        const bool packet_valid = gamepad_.update();
        status_.ps4_receiver_ready = ps4_receiver_.isReceiverPresent();
        status_.ps4_packet_bytes = ps4_receiver_.lastReadCount();
        status_.ps4_status_byte = ps4_receiver_.rawStatus();
        if (packet_valid && ps4_receiver_.isConnected()) {
            ps4_freshness_.mark_packet(now_us);
        }
        if (!status_.ps4_receiver_ready) {
            mark_ps4_lost(now_us);
        }
    }

    sample.gamepad_live = ps4_freshness_.live(now_us);
    status_.ps4_connected = sample.gamepad_live;
    if (sample.gamepad_live) sample.gamepad = gamepad_.state();

    if (status_.imu_ready) {
        sample.gyro_sample_valid = read_gyro_z_sensor_radps(
            sample.gyro_z_sensor_radps);
        if (!sample.gyro_sample_valid && !status_.imu_ready) {
            mark_imu_lost(now_us);
        }
    }

    return sample;
}

void OrcHardware::stop_all() { motors_.stop_all(); }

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
    Vec3f gyro{};
    if (!imu_.readGyro(gyro)) {
        status_.imu_sample_valid = false;
        if (++imu_read_failures_ >= kMaxImuReadFailures) {
            mark_imu_lost(micros());
        }
        return false;
    }
    imu_read_failures_ = 0;
    status_.imu_sample_valid = true;
    gyro_z_sensor_radps = gyro.z * kDegToRad;
    return true;
}

float OrcHardware::battery_voltage() {
    if (!status_.motor_driver_ready) return 0.0f;
    const float value = driver_.battery();
    status_.motor_driver_io_ok = driver_.communicationOk();
    return status_.motor_driver_io_ok ? value : 0.0f;
}

#endif  // ARDUINO
