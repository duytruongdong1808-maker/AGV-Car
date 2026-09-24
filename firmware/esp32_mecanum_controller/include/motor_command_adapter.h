#pragma once

#include <cmath>
#include <cstdint>

#include "hardware_map.h"
#include "interfaces.h"

// Host-testable bridge from the motor-driver API to the control-loop contract.
// Driver must provide setMotors(), stop(), and communicationOk().
template <typename Driver>
class MotorCommandAdapter final : public IMotors {
public:
    explicit MotorCommandAdapter(Driver& driver) : driver_(driver) {}

    bool set_velocity(int motor_id, float duty) override {
        if (motor_id < 0 || motor_id >= 4 || io_faulted_) return false;
        duty = std::fmax(-1.0f, std::fmin(1.0f, duty));
        const int percent = static_cast<int>(std::lround(
            duty * 100.0f * orc_profile::kWheelDirection[motor_id]));
        driver_.setMotors(orc_profile::kWheelPorts[motor_id], percent);
        if (!driver_.communicationOk()) {
            latch_io_fault();
            return false;
        }
        duty_[motor_id] = duty;
        return true;
    }

    float get_commanded_duty(int motor_id) const override {
        return motor_id >= 0 && motor_id < 4 ? duty_[motor_id] : 0.0f;
    }

    bool stop_all() override {
        driver_.stop(orc_profile::kWheelPorts[0] | orc_profile::kWheelPorts[1] |
                     orc_profile::kWheelPorts[2] | orc_profile::kWheelPorts[3]);
        const bool stopped = driver_.communicationOk();
        clear_cached_duties();
        if (!stopped) latch_io_fault();
        return stopped;
    }

    bool io_faulted() const { return io_faulted_; }

    void latch_io_fault() {
        if (!io_faulted_) {
            io_faulted_ = true;
        }
    }

    // Called only after driver.begin() and its stop transaction both succeed.
    void clear_io_fault() {
        io_faulted_ = false;
    }

private:
    void clear_cached_duties() {
        for (float& duty : duty_) duty = 0.0f;
    }

    Driver& driver_;
    float duty_[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    bool io_faulted_ = false;
};
