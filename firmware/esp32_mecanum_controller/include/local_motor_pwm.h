#pragma once
#ifdef ARDUINO
#include <Arduino.h>
#include <driver/ledc.h>
#include <driver/gpio.h>
#include "hardware_map.h"
#include "lidar/lidar_policy.h"

inline void force_hub_motor_pins_low() {
    gpio_deep_sleep_hold_dis();
    for (int pin : {orc_profile::kM3In1Pin, orc_profile::kM3In2Pin,
                    orc_profile::kM4In1Pin, orc_profile::kM4In2Pin}) {
        gpio_hold_dis(static_cast<gpio_num_t>(pin));
        digitalWrite(pin, LOW);
        pinMode(pin, OUTPUT);
    }
}

class LocalMotorPwm {
public:
    bool begin() {
        force_hub_motor_pins_low();
        const int pins[] = {orc_profile::kM3In1Pin, orc_profile::kM3In2Pin,
                            orc_profile::kM4In1Pin, orc_profile::kM4In2Pin};
        for (unsigned timer = 0; timer < 2; ++timer) {
            ledc_timer_config_t config{};
            config.speed_mode = LEDC_LOW_SPEED_MODE;
            config.timer_num = static_cast<ledc_timer_t>(timer);
            config.duty_resolution = static_cast<ledc_timer_bit_t>(timer ? lidar::kM4Bits : lidar::kM3Bits);
            config.freq_hz = timer ? lidar::kM4Frequency : lidar::kM3Frequency;
            config.clk_cfg = LEDC_AUTO_CLK;
            if (ledc_timer_config(&config) != ESP_OK) return fail();
        }
        for (unsigned channel = 0; channel < 4; ++channel) {
            ledc_channel_config_t config{};
            config.speed_mode = LEDC_LOW_SPEED_MODE;
            config.channel = static_cast<ledc_channel_t>(channel);
            config.timer_sel = static_cast<ledc_timer_t>(channel / 2);
            config.gpio_num = pins[channel];
            config.intr_type = LEDC_INTR_DISABLE;
            if (ledc_channel_config(&config) != ESP_OK) return fail();
        }
        ready_ = true;
        return true;
    }
    static bool write_driver(void* context, uint8_t port, int speed, bool brake) {
        auto& self = *static_cast<LocalMotorPwm*>(context);
        if (port == 8) {
            self.emergency_stop();
            // Positive M4 output is exclusively owned by the LDS02RR policy.
            return self.ready() && speed == 0;
        }
        if (port != 4 || !self.ready()) return false;
        speed = speed < -100 ? -100 : speed > 100 ? 100 : speed;
        const uint32_t duty = static_cast<uint32_t>(std::abs(speed) * 255 / 100);
        // Clear the opposite leg first when changing direction.
        if (brake) return self.write(0, 255) && self.write(1, 255);
        if (speed >= 0) return self.write(1, 0) && self.write(0, duty);
        return self.write(0, 0) && self.write(1, duty);
    }
    bool lidar_duty(float requested) {
        if (!ready()) { emergency_stop(); return false; }
        const float maximum = lidar::effective_max_duty(
            orc_profile::kMeasuredLidarMaxDuty, orc_profile::kLidarMotorBenchOverride);
        // ESP-IDF permits duty=2^resolution: 2048 is true constant HIGH at 11 bits.
        const uint32_t raw = lidar::raw_duty(requested, maximum);
        const bool off = write(3, 0);
        const bool applied = write(2, raw);
        lidar_raw_ = off && applied ? raw : 0;
        return off && applied;
    }
    void emergency_stop() {
        ++stop_epoch_;
        lidar_raw_ = 0;
        // Both legs must be attempted, even when one driver operation fails.
        if (ready_) { write(2, 0); write(3, 0); }
        else {
            digitalWrite(orc_profile::kM4In1Pin, LOW);
            digitalWrite(orc_profile::kM4In2Pin, LOW);
        }
    }
    bool ready() const { return ready_ && !fault_; }
    bool fault() const { return fault_; }
    uint32_t lidar_raw() const { return lidar_raw_; }
    uint32_t stop_epoch() const { return stop_epoch_; }
private:
    bool fail() {
        fault_ = true;
        for (unsigned i = 0; i < 4; ++i)
            ledc_stop(LEDC_LOW_SPEED_MODE, static_cast<ledc_channel_t>(i), 0);
        force_hub_motor_pins_low();
        return false;
    }
    bool write(unsigned channel, uint32_t duty) {
        const auto ch = static_cast<ledc_channel_t>(channel);
        if (ledc_set_duty(LEDC_LOW_SPEED_MODE, ch, duty) != ESP_OK ||
            ledc_update_duty(LEDC_LOW_SPEED_MODE, ch) != ESP_OK) return fail();
        return true;
    }
    bool ready_ = false, fault_ = false;
    uint32_t lidar_raw_ = 0, stop_epoch_ = 0;
};
#endif
