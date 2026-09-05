#include <gtest/gtest.h>
#include "pid/pid.h"

class PidControllerTest : public ::testing::Test {
protected:
    void SetUp() override {
        pid_ = PidController(0.5f, 0.2f, 0.05f, 0.9f, 0.5f);
    }
    PidController pid_{0.5f, 0.2f, 0.05f, 0.9f, 0.5f};
};

TEST_F(PidControllerTest, StepResponse) {
    float setpoint = 1.0f;
    float measured = 0.0f;
    float dt = 0.02f;  // 50 Hz
    
    float output = pid_.compute(setpoint, measured, dt);
    EXPECT_GT(output, 0.0f);  // Should be positive to accelerate
    EXPECT_LE(output, 0.9f);  // Saturated at max
}

TEST_F(PidControllerTest, ZeroErrorZeroOutput) {
    float setpoint = 1.0f;
    float measured = 1.0f;
    float dt = 0.02f;
    
    float output = pid_.compute(setpoint, measured, dt);
    EXPECT_NEAR(output, 0.0f, 0.01f);
}

TEST_F(PidControllerTest, AntiWindup) {
    float setpoint = 10.0f;  // Large setpoint
    float measured = 0.0f;
    float dt = 0.02f;
    
    // Call multiple times - integral should cap out, not grow unboundedly
    float prev_output = 0.0f;
    for (int i = 0; i < 100; i++) {
        float output = pid_.compute(setpoint, measured, dt);
        EXPECT_LE(output, 0.9f);
        if (i > 10) {
            // After initial transient, output should level off
            EXPECT_NEAR(output, prev_output, 0.01f);
        }
        prev_output = output;
    }
}

TEST_F(PidControllerTest, ZeroDtReturnsZero) {
    float output = pid_.compute(1.0f, 0.0f, 0.0f);
    EXPECT_EQ(output, 0.0f);
}

TEST_F(PidControllerTest, Reset) {
    pid_.compute(1.0f, 0.0f, 0.02f);
    pid_.reset();
    EXPECT_NEAR(pid_.get_integral_error(), 0.0f, 1e-6f);
}

TEST_F(PidControllerTest, OutputSaturation) {
    float setpoint = 100.0f;  // Huge error
    float measured = 0.0f;
    float dt = 0.02f;
    
    float output = pid_.compute(setpoint, measured, dt);
    EXPECT_LE(output, 0.9f);
}
