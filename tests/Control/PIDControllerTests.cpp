#include <gtest/gtest.h>
#include "Control/PIDController.h"
#include "Common/Types.h"

using namespace cubesat;

TEST(PIDController, ProportionalOutput) {
    PIDController::Gains g;
    g.Kp = 2.0; g.Ki = 0.0; g.Kd = 0.0; g.maxOutput = 100.0;
    PIDController pid{g};
    const double out = pid.compute(3.0, 0.01);
    EXPECT_NEAR(out, 6.0, 1e-10);
}

TEST(PIDController, IntegralAccumulates) {
    PIDController::Gains g;
    g.Kp = 0.0; g.Ki = 1.0; g.Kd = 0.0;
    g.maxOutput = 100.0; g.maxIntegral = 100.0;
    PIDController pid{g};
    pid.compute(1.0, 0.1);
    pid.compute(1.0, 0.1);
    // integral ≈ 0.2 → output = Ki * integral = 0.2
    EXPECT_NEAR(pid.integral(), 0.2, 1e-10);
}

TEST(PIDController, OutputClamped) {
    PIDController::Gains g;
    g.Kp = 100.0; g.Ki = 0.0; g.Kd = 0.0; g.maxOutput = 1.0;
    PIDController pid{g};
    const double out = pid.compute(1.0, 0.01);
    EXPECT_LE(out, 1.0);
}

TEST(PIDController, ResetClearsIntegral) {
    PIDController::Gains g;
    g.Kp = 0.0; g.Ki = 1.0; g.Kd = 0.0; g.maxOutput = 100.0; g.maxIntegral = 100.0;
    PIDController pid{g};
    pid.compute(1.0, 0.1);
    pid.reset();
    EXPECT_DOUBLE_EQ(pid.integral(), 0.0);
}

TEST(PIDController3, ThreeAxisIndependent) {
    PIDController::Gains g;
    g.Kp = 1.0; g.Ki = 0.0; g.Kd = 0.0; g.maxOutput = 100.0;
    PIDController3 pid{g};
    const Vector3<BodyFrame> err{1, 2, 3};
    const Vector3<BodyFrame> out = pid.compute(err, 0.01);
    EXPECT_NEAR(out.x(), 1.0, 1e-10);
    EXPECT_NEAR(out.y(), 2.0, 1e-10);
    EXPECT_NEAR(out.z(), 3.0, 1e-10);
}
