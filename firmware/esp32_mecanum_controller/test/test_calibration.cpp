#include <gtest/gtest.h>

#include <cmath>

#include "calibration/calibration.h"

namespace {

OdometryCalibration valid_calibration() {
    return {0.20f, 0.30f, 0.05f, 1000.0f, 1, 1, 1, 0.01f, true, 3.0f, 8.0f};
}
}  // namespace

TEST(CalibrationTest, GyroBiasAccumulatorComputesMeanAndDeviation) {
    GyroBiasAccumulator accumulator;
    EXPECT_FALSE(accumulator.add(NAN));
    EXPECT_TRUE(accumulator.add(0.1f));
    EXPECT_TRUE(accumulator.add(0.2f));
    EXPECT_TRUE(accumulator.add(0.3f));

    const GyroBiasEstimate estimate = accumulator.estimate();
    EXPECT_TRUE(estimate.valid);
    EXPECT_EQ(estimate.sample_count, 3u);
    EXPECT_NEAR(estimate.mean_radps, 0.2f, 1e-6f);
    EXPECT_NEAR(estimate.standard_deviation_radps,
                std::sqrt(2.0f / 300.0f), 1e-6f);
}

TEST(CalibrationTest, VersionedChecksumRecordRoundTripsThroughMemoryStore) {
    MemoryCalibrationStore store;
    const CalibrationRecord record = make_calibration_record(valid_calibration());

    EXPECT_TRUE(calibration_record_is_valid(record));
    EXPECT_TRUE(store.save(record));

    CalibrationRecord loaded;
    EXPECT_TRUE(store.load(loaded));
    EXPECT_EQ(loaded.version, CalibrationRecord::kVersion);
    EXPECT_FLOAT_EQ(loaded.calibration.gyro_z_bias_radps, 0.01f);
}

TEST(CalibrationTest, TamperingOrInvalidCalibrationIsRejected) {
    MemoryCalibrationStore store;
    CalibrationRecord record = make_calibration_record(valid_calibration());
    record.calibration.gyro_z_bias_radps += 0.1f;

    EXPECT_FALSE(calibration_record_is_valid(record));
    EXPECT_FALSE(store.save(record));

    record = make_calibration_record(valid_calibration());
    record.version++;
    EXPECT_FALSE(calibration_record_is_valid(record));
}
