#include <gtest/gtest.h>
#include "Dynamics/RigidBody3D.h"
#include "Dynamics/InertiaTensor.h"
#include "DataModels/SatelliteState.h"
#include <cmath>

using namespace cubesat;

// M2 DoD: InertiaTensor je symetrický a pozitivně definitní
TEST(InertiaTensor, DiagonalIsSymmetric) {
    const InertiaTensor I = InertiaTensor::diagonal(0.1, 0.05, 0.08);
    EXPECT_TRUE(I.isSymmetric());
}

TEST(InertiaTensor, DiagonalIsPositiveDefinite) {
    const InertiaTensor I = InertiaTensor::diagonal(0.1, 0.05, 0.08);
    EXPECT_TRUE(I.isPositiveDefinite());
}

TEST(InertiaTensor, FullTensorIsSymmetric) {
    const InertiaTensor I = InertiaTensor::full(0.1, 0.08, 0.06, 0.001, 0.002, 0.001);
    EXPECT_TRUE(I.isSymmetric());
}

TEST(InertiaTensor, FullTensorIsPositiveDefinite) {
    // Diagonal dominant → positive definite
    const InertiaTensor I = InertiaTensor::full(0.1, 0.08, 0.06, 0.001, 0.002, 0.001);
    EXPECT_TRUE(I.isPositiveDefinite());
}

TEST(InertiaTensor, InverseProduct) {
    const InertiaTensor I = InertiaTensor::diagonal(0.1, 0.05, 0.08);
    const Matrix3 prod = I.matrix() * I.inverseMatrix();
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            EXPECT_NEAR(prod(r,c), (r==c ? 1.0 : 0.0), 1e-12);
}

static SatelliteState makeState(double ox, double oy, double oz) {
    SatelliteState s;
    s.attitude = Quaternion<BodyFrame, InertialFrame>::identity();
    s.angularVelocity = Vector3<BodyFrame>{ox, oy, oz};
    return s;
}

// M3 DoD: angular momentum conserved with zero external torque
TEST(RigidBody3D, AngularMomentumConserved) {
    const InertiaTensor I = InertiaTensor::diagonal(0.1, 0.05, 0.08);
    RigidBody3D body{I};
    SatelliteState state = makeState(0.1, 0.2, 0.3);

    const Vector3<BodyFrame> L0 = body.angularMomentum(state);
    const Vector3<BodyFrame> zero{0, 0, 0};

    // Integrate for 1 s at 100 Hz
    for (int i = 0; i < 100; ++i)
        body.step(state, zero, 0.01);

    const Vector3<BodyFrame> L1 = body.angularMomentum(state);
    // Magnitude should be conserved
    EXPECT_NEAR(L1.norm(), L0.norm(), 1e-8);
}

// Quaternion norm must stay 1 after many steps
TEST(RigidBody3D, QuaternionNormConserved) {
    const InertiaTensor I = InertiaTensor::diagonal(0.1, 0.05, 0.08);
    RigidBody3D body{I};
    SatelliteState state = makeState(0.5, 0.3, -0.2);
    const Vector3<BodyFrame> zero{0, 0, 0};

    for (int i = 0; i < 1000; ++i)
        body.step(state, zero, 0.01);

    const double n = state.attitude.norm();
    EXPECT_NEAR(n, 1.0, 1e-10);
}

// Zero initial velocity → stays zero with no torque
TEST(RigidBody3D, NoTorqueNoMotion) {
    const InertiaTensor I = InertiaTensor::diagonal(0.1, 0.05, 0.08);
    RigidBody3D body{I};
    SatelliteState state = makeState(0.0, 0.0, 0.0);
    const Vector3<BodyFrame> zero{0, 0, 0};

    body.step(state, zero, 0.01);

    EXPECT_NEAR(state.angularVelocity.norm(), 0.0, 1e-15);
}

// Kinetic energy conserved (zero torque)
TEST(RigidBody3D, KineticEnergyConserved) {
    const InertiaTensor I = InertiaTensor::diagonal(0.1, 0.05, 0.08);
    RigidBody3D body{I};
    SatelliteState state = makeState(0.1, 0.2, 0.3);
    const Vector3<BodyFrame> zero{0, 0, 0};

    const double E0 = body.kineticEnergy(state);
    for (int i = 0; i < 100; ++i)
        body.step(state, zero, 0.01);
    const double E1 = body.kineticEnergy(state);

    EXPECT_NEAR(E1 / E0, 1.0, 1e-6);
}

// With stored wheel momentum h_w and no torque, the total angular momentum
// I·ω + h_w must be conserved in the inertial frame (gyroscopic coupling).
TEST(RigidBody3D, TotalMomentumConservedWithWheelMomentum) {
    const InertiaTensor I = InertiaTensor::diagonal(0.1, 0.05, 0.08);
    RigidBody3D body{I};
    SatelliteState state = makeState(0.1, -0.2, 0.15);
    const Vector3<BodyFrame> h_w{0.01, 0.02, -0.005};
    const Vector3<BodyFrame> zero{0, 0, 0};

    auto totalInertial = [&](const SatelliteState& s) {
        return s.attitude.rotate(body.angularMomentum(s) + h_w);
    };

    const Vector3<InertialFrame> H0 = totalInertial(state);
    for (int i = 0; i < 1000; ++i)
        body.step(state, zero, 0.01, h_w);
    const Vector3<InertialFrame> H1 = totalInertial(state);

    EXPECT_NEAR((H1 - H0).norm(), 0.0, 1e-9);

    // Without the ω × h_w term the body momentum alone would be conserved
    // instead — make sure the coupling actually changes the motion.
    SatelliteState uncoupled = makeState(0.1, -0.2, 0.15);
    for (int i = 0; i < 1000; ++i)
        body.step(uncoupled, zero, 0.01);
    EXPECT_GT((uncoupled.angularVelocity - state.angularVelocity).norm(), 1e-3);
}

TEST(InertiaTensor, RejectsNonPositiveDefinite) {
    EXPECT_THROW((void)InertiaTensor::diagonal(0.1, 0.0, 0.1), std::invalid_argument);
    EXPECT_THROW((void)InertiaTensor::diagonal(0.1, -0.05, 0.1), std::invalid_argument);
    EXPECT_NO_THROW((void)InertiaTensor::diagonal(0.1, 0.05, 0.08));
}
