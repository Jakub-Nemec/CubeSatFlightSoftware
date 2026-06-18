#include <gtest/gtest.h>
#include "Sensors/Gyroscope.h"
#include "DataModels/SatelliteState.h"
#include <cmath>

using namespace cubesat;

static SatelliteState makeState(double ox, double oy, double oz) {
    SatelliteState s;
    s.angularVelocity = Vector3<BodyFrame>{ox, oy, oz};
    s.attitude = Quaternion<BodyFrame, InertialFrame>::identity();
    return s;
}

TEST(Gyroscope, MeasurementNearTruth) {
    Gyroscope::Params p;
    p.noiseStddev = 1e-4;
    p.biasStddev  = 0.0;  // no drift for determinism check
    p.initialBias = 0.0;
    Gyroscope gyro{p, 42};

    const SatelliteState state = makeState(0.1, 0.2, 0.3);
    gyro.update(state, 0.01);
    const GyroMeasurement m = gyro.getMeasurement();

    EXPECT_TRUE(m.valid);
    EXPECT_NEAR(m.angularVelocity.x(), 0.1, 0.01);  // within 10x noise sigma
    EXPECT_NEAR(m.angularVelocity.y(), 0.2, 0.01);
    EXPECT_NEAR(m.angularVelocity.z(), 0.3, 0.01);
}

TEST(Gyroscope, FaultInjectsInvalidMeasurement) {
    Gyroscope::Params p;
    Gyroscope gyro{p, 42};
    gyro.injectFault(true);
    const SatelliteState state = makeState(0, 0, 0);
    gyro.update(state, 0.01);
    const GyroMeasurement m = gyro.getMeasurement();
    EXPECT_FALSE(m.valid);
}

// M6 DoD: noise statistics match specified parameters over a long sample
TEST(Gyroscope, NoiseStatisticsMatchParams) {
    constexpr double sigma = 0.02;  // [rad/s]
    Gyroscope::Params p;
    p.noiseStddev = sigma;
    p.biasStddev  = 0.0;
    p.initialBias = 0.0;
    Gyroscope gyro{p, 99999};

    const SatelliteState zero_state = makeState(0, 0, 0);
    constexpr int N = 10000;
    double sum_x = 0, sum_y = 0, sum_z = 0;
    double sum_sq_x = 0, sum_sq_y = 0, sum_sq_z = 0;

    for (int i = 0; i < N; ++i) {
        gyro.update(zero_state, 0.01);
        const GyroMeasurement m = gyro.getMeasurement();
        sum_x += m.angularVelocity.x();
        sum_y += m.angularVelocity.y();
        sum_z += m.angularVelocity.z();
        sum_sq_x += m.angularVelocity.x() * m.angularVelocity.x();
        sum_sq_y += m.angularVelocity.y() * m.angularVelocity.y();
        sum_sq_z += m.angularVelocity.z() * m.angularVelocity.z();
    }

    const double mean_x = sum_x / N;
    const double mean_y = sum_y / N;
    const double mean_z = sum_z / N;
    const double var_x  = sum_sq_x / N - mean_x * mean_x;
    const double var_y  = sum_sq_y / N - mean_y * mean_y;
    const double var_z  = sum_sq_z / N - mean_z * mean_z;

    // Mean ≈ 0 (within 4 sigma / sqrt(N))
    const double mean_tol = 4.0 * sigma / std::sqrt(static_cast<double>(N));
    EXPECT_NEAR(mean_x, 0.0, mean_tol);
    EXPECT_NEAR(mean_y, 0.0, mean_tol);
    EXPECT_NEAR(mean_z, 0.0, mean_tol);

    // Variance ≈ sigma² (within 20% for N=10000)
    EXPECT_NEAR(var_x, sigma * sigma, sigma * sigma * 0.2);
    EXPECT_NEAR(var_y, sigma * sigma, sigma * sigma * 0.2);
    EXPECT_NEAR(var_z, sigma * sigma, sigma * sigma * 0.2);
}

TEST(Gyroscope, DeterministicWithSameSeed) {
    Gyroscope::Params p;
    p.noiseStddev = 0.01;

    Gyroscope g1{p, 12345};
    Gyroscope g2{p, 12345};

    const SatelliteState state = makeState(0, 0, 0);
    g1.update(state, 0.01);
    g2.update(state, 0.01);

    const GyroMeasurement m1 = g1.getMeasurement();
    const GyroMeasurement m2 = g2.getMeasurement();
    EXPECT_DOUBLE_EQ(m1.angularVelocity.x(), m2.angularVelocity.x());
    EXPECT_DOUBLE_EQ(m1.angularVelocity.y(), m2.angularVelocity.y());
    EXPECT_DOUBLE_EQ(m1.angularVelocity.z(), m2.angularVelocity.z());
}
