#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>

#include "odometry/odometry.h"

namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kWheelRadius = 1.0f / (2.0f * kPi);

OdometryCalibration valid_calibration(int8_t e1_polarity = 1,
                                       int8_t e2_polarity = 1,
                                       int8_t gyro_polarity = 1,
                                       float gyro_bias_radps = 0.0f,
                                       bool gyro_bias_valid = true) {
    return {0.20f, 0.30f, kWheelRadius, 100.0f, e1_polarity,
            e2_polarity, gyro_polarity, gyro_bias_radps, gyro_bias_valid,
            3.0f, 8.0f};
}

class OdometryTest : public ::testing::Test {
protected:
    OdometryTest() : odometry_(valid_calibration()) {}

    Odometry odometry_;
};

TEST_F(OdometryTest, StartsAtOriginAndNeedsABaseline) {
    EXPECT_FLOAT_EQ(odometry_.get_pose().x, 0.0f);
    EXPECT_FLOAT_EQ(odometry_.get_pose().y, 0.0f);
    EXPECT_FLOAT_EQ(odometry_.get_pose().theta, 0.0f);
    EXPECT_EQ(odometry_.status(), OdometryStatus::kBaselinePending);

    EXPECT_FALSE(odometry_.update_from_ticks(123, -45, 0.0f, 0.02f));
    EXPECT_EQ(odometry_.status(), OdometryStatus::kBaselinePending);
    EXPECT_FALSE(odometry_.telemetry().valid);
    EXPECT_EQ(odometry_.telemetry().raw_e1_ticks, 123);
    EXPECT_EQ(odometry_.telemetry().raw_e2_ticks, -45);
}

TEST_F(OdometryTest, RearWheelEquationsRecoverForwardLateralAndYaw) {
    // Choose wheel velocities for vx=1.0, vy=0.2, wz=0.5.  With Lx+Ly=.5:
    // E1 = vx + vy - .5 wz = .95 m/s, E2 = vx - vy + .5 wz = 1.05 m/s.
    // One tick is exactly .01 m here.
    ASSERT_FALSE(odometry_.update_from_ticks(0, 0, 0.0f, 0.0f));
    ASSERT_TRUE(odometry_.update_from_ticks(95, 105, 0.5f, 1.0f));

    const OdometryTelemetry& telemetry = odometry_.telemetry();
    EXPECT_NEAR(telemetry.rear_left_velocity_mps, 0.95f, 1e-6f);
    EXPECT_NEAR(telemetry.rear_right_velocity_mps, 1.05f, 1e-6f);
    EXPECT_NEAR(telemetry.body_velocity.vx, 1.0f, 1e-6f);
    EXPECT_NEAR(telemetry.body_velocity.vy, 0.2f, 1e-6f);
    EXPECT_NEAR(telemetry.body_velocity.wz, 0.5f, 1e-6f);
    EXPECT_EQ(telemetry.delta_e1_ticks, 95);
    EXPECT_EQ(telemetry.delta_e2_ticks, 105);
}

TEST_F(OdometryTest, DirectForwardIntegration) {
    for (int i = 0; i < 50; ++i) {
        ASSERT_TRUE(odometry_.update(1.0f, 1.0f, 0.0f, 0.02f));
    }

    EXPECT_NEAR(odometry_.get_pose().x, 1.0f, 1e-5f);
    EXPECT_NEAR(odometry_.get_pose().y, 0.0f, 1e-5f);
    EXPECT_NEAR(odometry_.get_pose().theta, 0.0f, 1e-5f);
}

TEST_F(OdometryTest, DirectLateralIntegrationUsesRearWheelDifference) {
    // Left strafe (+vy) drives rear-left forward and rear-right backward.
    ASSERT_TRUE(odometry_.update(1.0f, -1.0f, 0.0f, 1.0f));

    EXPECT_NEAR(odometry_.get_velocity().vx, 0.0f, 1e-6f);
    EXPECT_NEAR(odometry_.get_velocity().vy, 1.0f, 1e-6f);
    EXPECT_NEAR(odometry_.get_pose().x, 0.0f, 1e-6f);
    EXPECT_NEAR(odometry_.get_pose().y, 1.0f, 1e-6f);
}

TEST_F(OdometryTest, RotationUsesCanonicalGyroZ) {
    for (int i = 0; i < 50; ++i) {
        const float rear_left = -0.5f * (kPi / 2.0f);
        const float rear_right = 0.5f * (kPi / 2.0f);
        ASSERT_TRUE(odometry_.update(rear_left, rear_right, kPi / 2.0f,
                                     0.02f));
    }

    EXPECT_NEAR(odometry_.get_pose().x, 0.0f, 1e-5f);
    EXPECT_NEAR(odometry_.get_pose().y, 0.0f, 1e-5f);
    EXPECT_NEAR(odometry_.get_pose().theta, kPi / 2.0f, 1e-5f);
    EXPECT_NEAR(odometry_.get_velocity().vy, 0.0f, 1e-6f);
}

TEST_F(OdometryTest, EncoderPolarityIsAppliedBeforeKinematics) {
    Odometry odometry(valid_calibration(-1, 1));
    ASSERT_FALSE(odometry.update_from_ticks(0, 0, 0.0f, 0.0f));
    ASSERT_TRUE(odometry.update_from_ticks(100, 100, 0.0f, 1.0f));

    EXPECT_EQ(odometry.telemetry().delta_e1_ticks, -100);
    EXPECT_EQ(odometry.telemetry().delta_e2_ticks, 100);
    EXPECT_NEAR(odometry.get_velocity().vx, 0.0f, 1e-6f);
    EXPECT_NEAR(odometry.get_velocity().vy, -1.0f, 1e-6f);
}

TEST_F(OdometryTest, GyroBiasAndPolarityAreApplied) {
    Odometry odometry(valid_calibration(1, 1, -1, 0.1f));
    ASSERT_FALSE(odometry.update_from_ticks(0, 0, 0.0f, 0.0f));
    ASSERT_TRUE(odometry.update_from_ticks(0, 0, 0.3f, 1.0f));

    EXPECT_NEAR(odometry.telemetry().gyro_z_radps, -0.2f, 1e-6f);
    EXPECT_NEAR(odometry.get_velocity().wz, -0.2f, 1e-6f);
    EXPECT_NEAR(odometry.get_velocity().vy, -0.1f, 1e-6f);
}

OdometryCalibration standstill_calibration(float bias = 0.0f) {
    OdometryCalibration calibration = valid_calibration(1, 1, 1, bias);
    calibration.standstill_gyro_correction = true;
    return calibration;
}

TEST(OdometryStandstillTest, DisabledByDefaultKeepsIntegratingStillGyro) {
    Odometry odometry(valid_calibration());
    ASSERT_FALSE(odometry.update_from_ticks(0, 0, 0.0f, 0.02f));
    for (int i = 0; i < 100; ++i) odometry.update_from_ticks(0, 0, 0.01f, 0.02f);
    EXPECT_NEAR(odometry.get_pose().theta, 0.02f, 1e-4f);
    EXPECT_FLOAT_EQ(odometry.gyro_bias_estimate(), 0.0f);
}

TEST(OdometryStandstillTest, HoldsYawAndLearnsBiasOnceEncodersStayStill) {
    Odometry odometry(standstill_calibration());
    ASSERT_FALSE(odometry.update_from_ticks(0, 0, 0.0f, 0.02f));
    for (int i = 0; i < 25; ++i) odometry.update_from_ticks(0, 0, 0.01f, 0.02f);
    const float theta_before_hold = odometry.get_pose().theta;
    EXPECT_GT(theta_before_hold, 0.0f);  // 0.5 s grace: still integrating
    for (int i = 0; i < 500; ++i) odometry.update_from_ticks(0, 0, 0.01f, 0.02f);
    EXPECT_FLOAT_EQ(odometry.get_pose().theta, theta_before_hold);
    EXPECT_FLOAT_EQ(odometry.get_velocity().wz, 0.0f);
    EXPECT_NEAR(odometry.gyro_bias_estimate(), 0.01f, 1e-4f);
}

TEST(OdometryStandstillTest, LearnedBiasCorrectsTheNextMotion) {
    Odometry odometry(standstill_calibration());
    ASSERT_FALSE(odometry.update_from_ticks(0, 0, 0.0f, 0.02f));
    for (int i = 0; i < 600; ++i) odometry.update_from_ticks(0, 0, 0.02f, 0.02f);
    ASSERT_TRUE(odometry.update_from_ticks(1, 1, 0.02f, 0.02f));
    EXPECT_NEAR(odometry.get_velocity().wz, 0.0f, 1e-3f);
}

TEST(OdometryStandstillTest, BiasEstimateStaysWithinLimitOfCalibration) {
    Odometry odometry(standstill_calibration(0.1f));
    ASSERT_FALSE(odometry.update_from_ticks(0, 0, 0.0f, 0.02f));
    // A slow real turn (robot carried) creeps the estimate but cannot drag it
    // more than 0.05 rad/s from the calibrated bias.
    float gyro = 0.1f;
    for (int i = 0; i < 4000; ++i) {
        gyro += 0.0002f;
        odometry.update_from_ticks(0, 0, gyro, 0.02f);
    }
    EXPECT_LE(odometry.gyro_bias_estimate(), 0.15f + 1e-6f);
}

TEST(OdometryStandstillTest, WheelMotionResetsTheStandstillTimer) {
    Odometry odometry(standstill_calibration());
    ASSERT_FALSE(odometry.update_from_ticks(0, 0, 0.0f, 0.02f));
    for (int i = 0; i < 30; ++i) odometry.update_from_ticks(0, 0, 0.0f, 0.02f);
    ASSERT_TRUE(odometry.update_from_ticks(5, -5, 0.5f, 0.02f));  // turning in place
    EXPECT_NEAR(odometry.get_velocity().wz, 0.5f, 1e-6f);
    ASSERT_TRUE(odometry.update_from_ticks(5, -5, 0.5f, 0.02f));  // wheels stop, gyro still reads
    EXPECT_NEAR(odometry.get_velocity().wz, 0.5f, 1e-6f);  // not yet stationary
}

TEST_F(OdometryTest, CumulativeTicksHandleOneSignedWrap) {
    const int32_t before_wrap = std::numeric_limits<int32_t>::max() - 5;
    const int32_t after_wrap = std::numeric_limits<int32_t>::min() + 5;

    ASSERT_FALSE(odometry_.update_from_ticks(before_wrap, before_wrap, 0.0f, 0.0f));
    ASSERT_TRUE(odometry_.update_from_ticks(after_wrap, after_wrap, 0.0f, 1.0f));

    EXPECT_EQ(wrapped_tick_delta(after_wrap, before_wrap), 11);
    EXPECT_EQ(odometry_.telemetry().delta_e1_ticks, 11);
    EXPECT_EQ(odometry_.telemetry().delta_e2_ticks, 11);
}

TEST_F(OdometryTest, ResetBaselineDiscardsCounterJump) {
    ASSERT_FALSE(odometry_.update_from_ticks(100, 100, 0.0f, 0.0f));
    ASSERT_TRUE(odometry_.update_from_ticks(200, 200, 0.0f, 1.0f));
    const float x_before_reset = odometry_.get_pose().x;

    odometry_.reset_tick_baseline(100000, -100000);
    ASSERT_TRUE(odometry_.update_from_ticks(100000, -100000, 0.0f, 1.0f));
    EXPECT_EQ(odometry_.telemetry().delta_e1_ticks, 0);
    EXPECT_EQ(odometry_.telemetry().delta_e2_ticks, 0);
    EXPECT_NEAR(odometry_.get_pose().x, x_before_reset, 1e-6f);

    ASSERT_TRUE(odometry_.update_from_ticks(100100, -99900, 0.0f, 1.0f));
    EXPECT_EQ(odometry_.telemetry().delta_e1_ticks, 100);
    EXPECT_EQ(odometry_.telemetry().delta_e2_ticks, 100);
}

TEST_F(OdometryTest, InvalidCalibrationNeverReportsValidOdometry) {
    OdometryCalibration calibration = valid_calibration();
    calibration.rear_left_encoder_polarity = 0;
    Odometry odometry(calibration);

    EXPECT_FALSE(odometry.calibration_valid());
    EXPECT_FALSE(odometry.update_from_ticks(100, 200, 0.0f, 0.02f));
    EXPECT_FALSE(odometry.update_from_ticks(120, 180, 0.0f, 0.02f));
    EXPECT_EQ(odometry.status(), OdometryStatus::kCalibrationMissing);
    EXPECT_FALSE(odometry.telemetry().valid);
    EXPECT_EQ(odometry.telemetry().raw_delta_e1_ticks, 20);
    EXPECT_EQ(odometry.telemetry().raw_delta_e2_ticks, -20);
    EXPECT_EQ(odometry.telemetry().delta_e1_ticks, 0);
}

TEST_F(OdometryTest, InvalidGyroSampleDoesNotAdvancePoseAsValid) {
    ASSERT_FALSE(odometry_.update_from_ticks(0, 0, 0.0f, 0.0f));
    EXPECT_FALSE(odometry_.update_from_ticks(10, 10, 0.0f, 1.0f, false));
    EXPECT_EQ(odometry_.status(), OdometryStatus::kInvalidSample);
    EXPECT_FALSE(odometry_.telemetry().valid);
}

TEST_F(OdometryTest, MissingEncoderSampleInvalidatesPreviouslyValidOdometry) {
    ASSERT_FALSE(odometry_.update_from_ticks(0, 0, 0.0f, 0.0f));
    ASSERT_TRUE(odometry_.update_from_ticks(1, 1, 0.0f, 1.0f));
    ASSERT_TRUE(odometry_.is_ready());

    odometry_.invalidate_sample();

    EXPECT_FALSE(odometry_.is_ready());
    EXPECT_FALSE(odometry_.telemetry().valid);
    EXPECT_EQ(odometry_.status(), OdometryStatus::kInvalidSample);
}

TEST_F(OdometryTest, MissingEncoderSampleRequiresANewTickBaseline) {
    ASSERT_FALSE(odometry_.update_from_ticks(0, 0, 0.0f, 0.0f));
    ASSERT_TRUE(odometry_.update_from_ticks(1, 1, 0.0f, 1.0f));
    const float pose_before_gap = odometry_.get_pose().x;

    odometry_.invalidate_sample();

    EXPECT_FALSE(odometry_.update_from_ticks(1000, -1000, 0.0f, 1.0f));
    EXPECT_FALSE(odometry_.is_ready());
    EXPECT_EQ(odometry_.telemetry().delta_e1_ticks, 0);
    EXPECT_EQ(odometry_.telemetry().delta_e2_ticks, 0);
    EXPECT_NEAR(odometry_.get_pose().x, pose_before_gap, 1e-6f);

    ASSERT_TRUE(odometry_.update_from_ticks(1001, -999, 0.0f, 1.0f));
    EXPECT_EQ(odometry_.telemetry().delta_e1_ticks, 1);
    EXPECT_EQ(odometry_.telemetry().delta_e2_ticks, 1);
    EXPECT_NEAR(odometry_.get_pose().x, pose_before_gap + 0.01f, 1e-6f);
}

TEST_F(OdometryTest, ImplausibleEncoderDeltaResetsBaselineWithoutPoseJump) {
    ASSERT_FALSE(odometry_.update_from_ticks(0, 0, 0.0f, 0.0f));
    EXPECT_FALSE(odometry_.update_from_ticks(100000, -100000, 0.0f, 1.0f));
    EXPECT_EQ(odometry_.status(), OdometryStatus::kOutlier);
    EXPECT_TRUE(odometry_.telemetry().outlier);
    EXPECT_FALSE(odometry_.telemetry().valid);
    EXPECT_FLOAT_EQ(odometry_.get_pose().x, 0.0f);
    EXPECT_FLOAT_EQ(odometry_.get_pose().y, 0.0f);

    // The rejected sample became the new baseline, so a normal next sample
    // does not replay the counter jump into the pose.
    EXPECT_TRUE(odometry_.update_from_ticks(100001, -99999, 0.0f, 1.0f));
    EXPECT_NEAR(odometry_.get_velocity().vx, 0.01f, 1e-6f);
}

TEST_F(OdometryTest, ResetPoseWrapsTheta) {
    odometry_.reset(2.0f, 3.0f, 3.0f * kPi);

    EXPECT_FLOAT_EQ(odometry_.get_pose().x, 2.0f);
    EXPECT_FLOAT_EQ(odometry_.get_pose().y, 3.0f);
    EXPECT_NEAR(odometry_.get_pose().theta, kPi, 1e-6f);
}

TEST_F(OdometryTest, ZeroDtIsInvalidAndDoesNotMove) {
    EXPECT_FALSE(odometry_.update(1.0f, 1.0f, 1.0f, 0.0f));
    EXPECT_EQ(odometry_.status(), OdometryStatus::kInvalidSample);
    EXPECT_FLOAT_EQ(odometry_.get_pose().x, 0.0f);
    EXPECT_FLOAT_EQ(odometry_.get_pose().y, 0.0f);
    EXPECT_FLOAT_EQ(odometry_.get_pose().theta, 0.0f);
}

TEST_F(OdometryTest, SyntheticOutlierClearsPreviousValidFlag) {
    ASSERT_TRUE(odometry_.update(0.5f, 0.5f, 0.0f, 0.1f));
    ASSERT_TRUE(odometry_.telemetry().valid);

    EXPECT_FALSE(odometry_.update(100.0f, 0.5f, 0.0f, 0.1f));
    EXPECT_EQ(odometry_.status(), OdometryStatus::kOutlier);
    EXPECT_TRUE(odometry_.telemetry().outlier);
    EXPECT_FALSE(odometry_.telemetry().valid);
}

}  // namespace
