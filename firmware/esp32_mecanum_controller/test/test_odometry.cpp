#include <gtest/gtest.h>
#include <cmath>
#include "odometry/odometry.h"

class OdometryTest : public ::testing::Test {
protected:
    void SetUp() override {
        odometry_ = Odometry(0.22f, 0.23f, 0.075f, 360.0f);
    }
    Odometry odometry_{0.22f, 0.23f, 0.075f, 360.0f};
};

TEST_F(OdometryTest, InitialPoseAtOrigin) {
    const Pose& p = odometry_.get_pose();
    EXPECT_FLOAT_EQ(p.x, 0.0f);
    EXPECT_FLOAT_EQ(p.y, 0.0f);
    EXPECT_FLOAT_EQ(p.theta, 0.0f);
}

TEST_F(OdometryTest, StraightLineIntegration) {
    // Move forward at 1.0 m/s for 1 second (20 updates @ 50 Hz)
    float v = 1.0f;  // m/s forward
    float dt = 0.02f;  // 50 Hz
    
    for (int i = 0; i < 50; i++) {
        odometry_.update(v, v, 0.0f, dt);
    }
    
    const Pose& p = odometry_.get_pose();
    EXPECT_NEAR(p.x, 1.0f, 0.01f);  // Should be ~1 meter
    EXPECT_NEAR(p.y, 0.0f, 0.01f);
    EXPECT_NEAR(p.theta, 0.0f, 0.01f);
}

TEST_F(OdometryTest, RotationFromGyro) {
    // Rotate in place at pi/2 rad/s for 1 second (20 updates @ 50 Hz)
    // This should produce a 90-degree turn
    float wz = M_PI / 2.0f;  // rad/s
    float dt = 0.02f;
    
    for (int i = 0; i < 50; i++) {
        odometry_.update(0.0f, 0.0f, wz, dt);
    }
    
    const Pose& p = odometry_.get_pose();
    EXPECT_NEAR(p.x, 0.0f, 0.01f);
    EXPECT_NEAR(p.y, 0.0f, 0.01f);
    EXPECT_NEAR(p.theta, M_PI / 2.0f, 0.05f);  // ~90 degrees
}

TEST_F(OdometryTest, ResetPose) {
    odometry_.update(1.0f, 1.0f, 0.0f, 0.02f);
    odometry_.reset(2.0f, 3.0f, M_PI / 4.0f);
    
    const Pose& p = odometry_.get_pose();
    EXPECT_FLOAT_EQ(p.x, 2.0f);
    EXPECT_FLOAT_EQ(p.y, 3.0f);
    EXPECT_FLOAT_EQ(p.theta, M_PI / 4.0f);
}

TEST_F(OdometryTest, ZeroDtIsNoop) {
    odometry_.update(1.0f, 1.0f, 1.0f, 0.0f);
    const Pose& p = odometry_.get_pose();
    EXPECT_NEAR(p.x, 0.0f, 1e-6f);
    EXPECT_NEAR(p.y, 0.0f, 1e-6f);
    EXPECT_NEAR(p.theta, 0.0f, 1e-6f);
}

TEST_F(OdometryTest, ThetaWrapping) {
    // Rotate more than 2*pi
    float wz = 2.0f * M_PI + 0.1f;  // rad/s
    float dt = 0.02f;
    
    for (int i = 0; i < 50; i++) {
        odometry_.update(0.0f, 0.0f, wz, dt);
    }
    
    const Pose& p = odometry_.get_pose();
    // theta should wrap to [-pi, pi]
    EXPECT_GT(p.theta, -M_PI);
    EXPECT_LT(p.theta, M_PI);
}
