#include <gtest/gtest.h>
#include "Control/BDotController.h"
#include "Common/Types.h"

using namespace cubesat;

TEST(BDotController, FirstCallReturnsZero) {
    BDotController ctrl;
    const Vector3<BodyFrame> B{1e-5, 2e-5, 3e-5};
    const Vector3<BodyFrame> m = ctrl.compute(B, 0.01);
    // First call: no previous B, so Ḃ = 0 → m = 0
    EXPECT_NEAR(m.norm(), 0.0, 1e-15);
}

TEST(BDotController, ComputesDipoleFromBDot) {
    BDotController::Params p;
    p.gain = 1000.0; p.maxDipole = 10.0;
    BDotController ctrl{p};

    const Vector3<BodyFrame> B1{0, 0, 1e-5};
    const Vector3<BodyFrame> B2{0, 0, 2e-5};  // Ḃ = 1e-5/0.01 = 1e-3 T/s

    ctrl.compute(B1, 0.01);
    const Vector3<BodyFrame> m = ctrl.compute(B2, 0.01);
    // m = -k * Ḃ = -1000 * (1e-3) Z = -1.0 Z
    EXPECT_NEAR(m.x(), 0.0, 1e-10);
    EXPECT_NEAR(m.y(), 0.0, 1e-10);
    EXPECT_NEAR(m.z(), -1.0, 1e-10);
}

TEST(BDotController, OutputClamped) {
    BDotController::Params p;
    p.gain = 1e8; p.maxDipole = 0.2;
    BDotController ctrl{p};

    const Vector3<BodyFrame> B1{0, 0, 0};
    const Vector3<BodyFrame> B2{0, 0, 1.0};  // very large Ḃ
    ctrl.compute(B1, 0.01);
    const Vector3<BodyFrame> m = ctrl.compute(B2, 0.01);
    EXPECT_LE(m.norm(), p.maxDipole + 1e-12);
}

TEST(BDotController, ResetClearsState) {
    BDotController ctrl;
    const Vector3<BodyFrame> B{1e-5, 0, 0};
    ctrl.compute(B, 0.01);
    ctrl.reset();
    // After reset, next call should again return zero
    const Vector3<BodyFrame> m = ctrl.compute(B, 0.01);
    EXPECT_NEAR(m.norm(), 0.0, 1e-15);
}
