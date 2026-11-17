#pragma once

#include <cmath>
#include <cstdint>

#include "hardware_map.h"
#include "drivers/interfaces.h"

// Host-testable bridge from the motor-driver API to the control-loop contract.
// Driver must provide setMotors(), stop(), and communicationOk().
template <typename Driver>
class MotorCommandAdapter final : public IMotors, public IConveyor {
public:
    explicit MotorCommandAdapter(Driver& driver) : driver_(driver) {}

    bool set_velocity(int motor_id, float duty) override {
        // fmin/fmax would turn NaN into a finite endpoint on some platforms,
        // and converting any non-finite value to int is undefined. Reject it
        // before clamping or touching the driver.
        if (motor_id < 0 || motor_id >= 4 || io_faulted_ ||
            !std::isfinite(duty)) {
            return false;
        }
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

    bool set_percent(int percent) override {
        if (io_faulted_) return false;
        percent = clamp_percent(percent);
        driver_.setMotors(orc_profile::kConveyorPort,
                          percent * orc_profile::kConveyorDirection);
        if (!driver_.communicationOk()) {
            latch_io_fault();
            return false;
        }
        conveyor_percent_ = percent;
        return true;
    }

    bool stop() override {
        driver_.stop(orc_profile::kConveyorPort);
        const bool stopped = driver_.communicationOk();
        conveyor_percent_ = 0;
        if (!stopped) latch_io_fault();
        return stopped;
    }

    int get_commanded_percent() const override { return conveyor_percent_; }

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
    static int clamp_percent(int percent) {
        return percent < -100 ? -100 : percent > 100 ? 100 : percent;
    }

    void clear_cached_duties() {
        for (float& duty : duty_) duty = 0.0f;
    }

    Driver& driver_;
    float duty_[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    int conveyor_percent_ = 0;
    bool io_faulted_ = false;
};
