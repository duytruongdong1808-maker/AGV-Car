#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>

#include "odometry/odometry.h"

struct GyroBiasEstimate {
    bool valid = false;
    uint32_t sample_count = 0;
    float mean_radps = 0.0f;
    float standard_deviation_radps = 0.0f;
};

class GyroBiasAccumulator {
public:
    void reset() {
        count_ = 0;
        sum_ = 0.0;
        sum_squared_ = 0.0;
    }

    bool add(float gyro_z_sensor_radps) {
        if (!std::isfinite(gyro_z_sensor_radps)) return false;
        const double sample = static_cast<double>(gyro_z_sensor_radps);
        ++count_;
        sum_ += sample;
        sum_squared_ += sample * sample;
        return true;
    }

    GyroBiasEstimate estimate() const {
        if (count_ == 0) return {};
        const double mean = sum_ / static_cast<double>(count_);
        const double variance = std::fmax(
            0.0, sum_squared_ / static_cast<double>(count_) - mean * mean);
        return {true, count_, static_cast<float>(mean),
                static_cast<float>(std::sqrt(variance))};
    }

    uint32_t sample_count() const { return count_; }

private:
    uint32_t count_ = 0;
    double sum_ = 0.0;
    double sum_squared_ = 0.0;
};

struct CalibrationRecord {
    static constexpr uint32_t kMagic = 0x4F52434Bu;  // "ORCK"
    static constexpr uint16_t kVersion = 1;

    uint32_t magic = kMagic;
    uint16_t version = kVersion;
    uint16_t reserved = 0;
    OdometryCalibration calibration{};
    uint32_t checksum = 0;
};

inline uint32_t calibration_hash_update(uint32_t hash, const void* data,
                                        size_t size) {
    const auto* bytes = static_cast<const uint8_t*>(data);
    for (size_t i = 0; i < size; ++i) {
        hash ^= bytes[i];
        hash *= 16777619u;
    }
    return hash;
}

inline uint32_t calibration_record_checksum(const CalibrationRecord& record) {
    uint32_t hash = 2166136261u;
    hash = calibration_hash_update(hash, &record.magic, sizeof(record.magic));
    hash = calibration_hash_update(hash, &record.version, sizeof(record.version));
    hash = calibration_hash_update(hash, &record.reserved, sizeof(record.reserved));
    hash = calibration_hash_update(hash, &record.calibration.wheel_base_x_m,
                                   sizeof(float));
    hash = calibration_hash_update(hash, &record.calibration.wheel_base_y_m,
                                   sizeof(float));
    hash = calibration_hash_update(hash, &record.calibration.wheel_radius_m,
                                   sizeof(float));
    hash = calibration_hash_update(hash, &record.calibration.ticks_per_wheel_rev,
                                   sizeof(float));
    hash = calibration_hash_update(
        hash, &record.calibration.rear_left_encoder_polarity, sizeof(int8_t));
    hash = calibration_hash_update(
        hash, &record.calibration.rear_right_encoder_polarity, sizeof(int8_t));
    hash = calibration_hash_update(hash, &record.calibration.gyro_z_polarity,
                                   sizeof(int8_t));
    hash = calibration_hash_update(hash, &record.calibration.gyro_z_bias_radps,
                                   sizeof(float));
    const uint8_t bias_valid = record.calibration.gyro_z_bias_valid ? 1 : 0;
    hash = calibration_hash_update(hash, &bias_valid, sizeof(bias_valid));
    hash = calibration_hash_update(hash,
                                   &record.calibration.max_wheel_velocity_mps,
                                   sizeof(float));
    hash = calibration_hash_update(hash, &record.calibration.max_gyro_z_radps,
                                   sizeof(float));
    return hash;
}

inline CalibrationRecord make_calibration_record(
    const OdometryCalibration& calibration) {
    CalibrationRecord record;
    record.calibration = calibration;
    record.checksum = calibration_record_checksum(record);
    return record;
}

inline bool calibration_record_is_valid(const CalibrationRecord& record) {
    return record.magic == CalibrationRecord::kMagic &&
           record.version == CalibrationRecord::kVersion &&
           record.calibration.is_valid() &&
           record.checksum == calibration_record_checksum(record);
}

// Hardware-independent persistence contract.  An ESP32 NVS backend can be
// added without changing runtime validation or diagnostic confirmation rules.
class ICalibrationStore {
public:
    virtual ~ICalibrationStore() = default;
    virtual bool load(CalibrationRecord& record) = 0;
    virtual bool save(const CalibrationRecord& record) = 0;
    virtual void clear() = 0;
};

class MemoryCalibrationStore final : public ICalibrationStore {
public:
    bool load(CalibrationRecord& record) override {
        if (!present_) return false;
        record = record_;
        return calibration_record_is_valid(record_);
    }

    bool save(const CalibrationRecord& record) override {
        if (!calibration_record_is_valid(record)) return false;
        record_ = record;
        present_ = true;
        return true;
    }

    void clear() override {
        present_ = false;
        record_ = {};
    }

private:
    CalibrationRecord record_{};
    bool present_ = false;
};
