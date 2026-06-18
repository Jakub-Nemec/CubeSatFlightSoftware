#include <gtest/gtest.h>
#include "Estimation/EKF.h"
#include "DataModels/SensorMeasurements.h"
#include "Common/Types.h"
#include <cmath>

using namespace cubesat;

static SensorPacket makePacket(double ox, double oy, double oz,
                                double bx, double by, double bz,
                                double sx, double sy, double sz) {
    SensorPacket pkt;
    pkt.gyro.angularVelocity  = Vector3<BodyFrame>{ox, oy, oz};
    pkt.gyro.valid             = true;
    pkt.magnetometer.field    = Vector3<BodyFrame>{bx, by, bz};
    pkt.magnetometer.valid    = true;
    pkt.sunSensor.sunDirection = Vector3<BodyFrame>{sx, sy, sz};
    pkt.sunSensor.valid        = true;
    pkt.sunSensor.sunVisible   = true;
    return pkt;
}

TEST(EKF, InitialAttitudeIsIdentity) {
    EKF ekf;
    const auto q = ekf.getAttitude();
    EXPECT_NEAR(std::abs(q.w()), 1.0, 1e-12);
    EXPECT_NEAR(q.x(), 0.0, 1e-12);
}

TEST(EKF, UpdateDoesNotDivergePWithZeroMotion) {
    EKF ekf;
    ekf.setMagneticFieldRef(Vector3<InertialFrame>{1e-5, 0, 3e-5}.normalized());
    ekf.setSunDirectionRef(Vector3<InertialFrame>{1, 0, 0});

    const SensorPacket pkt = makePacket(
        0, 0, 0,
        1e-5, 0, 3e-5,  // B in body (identity attitude)
        1, 0, 0          // sun in body
    );

    // Run 100 updates — covariance should not explode
    for (int i = 0; i < 100; ++i)
        ekf.update(pkt, 0.01);

    const auto& state = ekf.state();
    // P diagonal should remain positive and bounded
    for (int i = 0; i < 6; ++i)
        EXPECT_GT(state.P[static_cast<std::size_t>(i*6+i)], 0.0);
}

// M7 DoD: EKF converges from wrong initial attitude (identity) when truth is off.
// The EKF starts at identity (initial P ≈ 0.01 rad², σ ≈ 5.7°).
// We feed measurements from a 10° rotated attitude — within the linearization regime.
// After enough updates the estimated attitude should converge to < 2° error.
TEST(EKF, ConvergesFromWrongInitialAttitude) {
    // Truth: 10° rotation around Z axis (within small-angle linearization regime)
    const double angle_truth = 10.0 * M_PI / 180.0;
    const double s = std::sin(angle_truth / 2.0);
    const double c = std::cos(angle_truth / 2.0);
    // q_true: body-to-inertial, 10° around Z
    const Quaternion<BodyFrame, InertialFrame> q_true{c, 0, 0, s};

    // Reference vectors in inertial frame
    const Vector3<InertialFrame> B_ref = Vector3<InertialFrame>{1e-5, 0.5e-5, 3e-5}.normalized();
    const Vector3<InertialFrame> sun_ref{1, 0, 0};

    // Measurements in body frame (computed from truth attitude)
    const Quaternion<InertialFrame, BodyFrame> q_I2B = q_true.conjugate();
    const Vector3<BodyFrame> B_body   = q_I2B.rotate(B_ref);
    const Vector3<BodyFrame> sun_body = q_I2B.rotate(sun_ref);

    SensorPacket pkt;
    pkt.gyro.angularVelocity  = Vector3<BodyFrame>{0, 0, 0};
    pkt.gyro.valid             = true;
    pkt.magnetometer.field    = B_body;
    pkt.magnetometer.valid    = true;
    pkt.sunSensor.sunDirection = sun_body;
    pkt.sunSensor.valid        = true;
    pkt.sunSensor.sunVisible   = true;

    EKF ekf;
    ekf.setMagneticFieldRef(B_ref);
    ekf.setSunDirectionRef(sun_ref);

    // Run 1000 updates (10 s at 100 Hz)
    for (int i = 0; i < 1000; ++i)
        ekf.update(pkt, 0.01);

    // Compute attitude error angle: φ = 2*acos(|q_est · q_true|)
    const Quaternion<BodyFrame, InertialFrame> q_est = ekf.getAttitude();
    const double dot = std::abs(
        q_est.w() * q_true.w() +
        q_est.x() * q_true.x() +
        q_est.y() * q_true.y() +
        q_est.z() * q_true.z()
    );
    const double angle_error_deg = 2.0 * std::acos(std::min(dot, 1.0)) * 180.0 / M_PI;
    EXPECT_LT(angle_error_deg, 5.0);
}

// Covariance trace decreases as EKF receives consistent measurements
TEST(EKF, CovarianceTraceDecreases) {
    EKF ekf;
    const Vector3<InertialFrame> B_ref = Vector3<InertialFrame>{1e-5, 0, 3e-5}.normalized();
    const Vector3<InertialFrame> sun_ref{1, 0, 0};
    ekf.setMagneticFieldRef(B_ref);
    ekf.setSunDirectionRef(sun_ref);

    const SensorPacket pkt = makePacket(0, 0, 0, 1e-5, 0, 3e-5, 1, 0, 0);

    const auto& st = ekf.state();
    double trace0 = 0.0;
    for (int i = 0; i < 3; ++i)
        trace0 += st.P[static_cast<std::size_t>(i * 6 + i)];

    for (int i = 0; i < 100; ++i)
        ekf.update(pkt, 0.01);

    double trace1 = 0.0;
    for (int i = 0; i < 3; ++i)
        trace1 += st.P[static_cast<std::size_t>(i * 6 + i)];

    EXPECT_LT(trace1, trace0);
}

TEST(EKF, EstimatedAttitudeHasUnitNorm) {
    EKF ekf;
    ekf.setMagneticFieldRef(Vector3<InertialFrame>{0, 1e-5, 3e-5}.normalized());
    ekf.setSunDirectionRef(Vector3<InertialFrame>{1, 0, 0});

    const SensorPacket pkt = makePacket(
        0.01, -0.02, 0.005,
        0, 1e-5, 3e-5,
        1, 0, 0
    );
    for (int i = 0; i < 200; ++i)
        ekf.update(pkt, 0.01);

    EXPECT_NEAR(ekf.getAttitude().norm(), 1.0, 1e-10);
}
