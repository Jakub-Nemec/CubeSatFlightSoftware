#include <gtest/gtest.h>
#include "Actuators/Magnetorquer.h"
#include "Common/Types.h"

using namespace cubesat;

TEST(Magnetorquer, TorqueIsZeroWithZeroField) {
    Magnetorquer mtq;
    mtq.setMagneticField(Vector3<BodyFrame>{0, 0, 0});
    const Vector3<BodyFrame> cmd{0.1, 0, 0};
    const Vector3<BodyFrame> tau = mtq.applyTorque(cmd);
    EXPECT_NEAR(tau.norm(), 0.0, 1e-15);
}

TEST(Magnetorquer, TorqueIsMCrossB) {
    Magnetorquer mtq;
    // m along X, B along Y → τ = m × B = |m||B| Z
    mtq.setMagneticField(Vector3<BodyFrame>{0, 2e-5, 0});
    const Vector3<BodyFrame> cmd{0.1, 0, 0};
    const Vector3<BodyFrame> tau = mtq.applyTorque(cmd);
    // τ_z = mx * By = 0.1 * 2e-5 = 2e-6
    EXPECT_NEAR(tau.x(), 0.0, 1e-12);
    EXPECT_NEAR(tau.y(), 0.0, 1e-12);
    EXPECT_NEAR(tau.z(), 0.1 * 2e-5, 1e-12);
}

TEST(Magnetorquer, DipoleClamped) {
    Magnetorquer::Params p;
    p.maxDipole = 0.1;
    Magnetorquer mtq{p};
    mtq.setMagneticField(Vector3<BodyFrame>{0, 1e-4, 0});
    // Command exceeds max
    const Vector3<BodyFrame> cmd{1.0, 0, 0};
    mtq.applyTorque(cmd);
    EXPECT_TRUE(mtq.isSaturated());
}

TEST(Magnetorquer, FaultReturnsZeroTorque) {
    Magnetorquer mtq;
    mtq.injectFault(true);
    mtq.setMagneticField(Vector3<BodyFrame>{0, 2e-5, 0});
    const Vector3<BodyFrame> tau = mtq.applyTorque(Vector3<BodyFrame>{0.1, 0, 0});
    EXPECT_NEAR(tau.norm(), 0.0, 1e-15);
}
