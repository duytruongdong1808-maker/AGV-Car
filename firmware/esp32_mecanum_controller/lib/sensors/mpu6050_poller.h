#pragma once

#include <cstdint>
#include <cstddef>

#include "control_loop/runtime_policy.h"

// Project-owned bounded initialization; never calls the vendor's blocking
// begin(). Wire is owned by the control task. One register action per tick.
template <typename WireBus>
class Mpu6050Poller {
public:
    explicit Mpu6050Poller(WireBus& bus) : bus_(bus) {}

    void reset() { phase_ = Phase::kProbe0; ready_ = false; retry_.reset(); }
    void lost(uint32_t now_us) {
        phase_ = Phase::kProbe0;
        ready_ = false;
        retry_.schedule(now_us);
    }
    bool ready() const { return ready_; }

    bool service(uint32_t now_us) {
        if (ready_ || !retry_.due(now_us)) return ready_;
        bool ok = true;
        uint8_t id = 0;
        switch (phase_) {
            case Phase::kProbe0:
                address_ = 0x68;
                if (read(0x75, &id, 1) && (id & 0x7e) == 0x68) {
                    phase_ = Phase::kWake;
                } else {
                    phase_ = Phase::kProbe1;
                }
                return false;
            case Phase::kProbe1:
                address_ = 0x69;
                ok = read(0x75, &id, 1) && (id & 0x7e) == 0x68;
                if (ok) phase_ = Phase::kWake;
                break;
            case Phase::kWake:
                ok = write(0x6b, 0x01);
                if (ok) { wake_us_ = now_us; phase_ = Phase::kWait; }
                break;
            case Phase::kWait:
                if (now_us - wake_us_ >= 200000u) phase_ = Phase::kBypass;
                return false;
            case Phase::kBypass:
                ok = write(0x37, 0x02);
                if (ok) phase_ = Phase::kUserControl;
                break;
            case Phase::kUserControl:
                ok = write(0x6a, 0x00);
                if (ok) phase_ = Phase::kAccelRange;
                break;
            case Phase::kAccelRange:
                ok = write(0x1c, 0x08);
                if (ok) phase_ = Phase::kGyroRange;
                break;
            case Phase::kGyroRange:
                ok = write(0x1b, 0x08);
                ready_ = ok;
                break;
        }
        if (!ok) lost(now_us);
        return ready_;
    }

    bool read_gyro_z(float& radps) {
        uint8_t data[2]{};
        if (!ready_ || !read(0x47, data, 2)) return false;
        const int16_t raw = static_cast<int16_t>(
            (static_cast<uint16_t>(data[0]) << 8) | data[1]);
        radps = static_cast<float>(raw) / 65.5f *
                (3.14159265358979323846f / 180.0f);
        return true;
    }

private:
    enum class Phase { kProbe0, kProbe1, kWake, kWait, kBypass,
                       kUserControl, kAccelRange, kGyroRange };
    bool write(uint8_t reg, uint8_t value) {
        bus_.beginTransmission(address_);
        bus_.write(reg);
        bus_.write(value);
        return bus_.endTransmission() == 0;
    }
    bool read(uint8_t reg, uint8_t* out, size_t length) {
        bus_.beginTransmission(address_);
        bus_.write(reg);
        if (bus_.endTransmission(false) != 0) return false;
        const size_t count = bus_.requestFrom(static_cast<int>(address_),
                                            static_cast<int>(length));
        if (count != length) {
            for (size_t i = 0; i < count; ++i) bus_.read();
            return false;
        }
        for (size_t i = 0; i < length; ++i) out[i] = bus_.read();
        return true;
    }
    WireBus& bus_;
    Phase phase_ = Phase::kProbe0;
    ReconnectBackoff retry_{1000000};
    uint32_t wake_us_ = 0;
    uint8_t address_ = 0x68;
    bool ready_ = false;
};
