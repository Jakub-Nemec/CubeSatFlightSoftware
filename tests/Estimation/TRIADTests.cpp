#include <gtest/gtest.h>
#include "Estimation/TRIAD.h"
#include "Common/Types.h"
#include <cmath>

using namespace cubesat;

// With identity attitude, body vectors == reference vectors
TEST(TRIAD, IdentityAttitude) {
    const Vector3<BodyFrame>     r1b{1, 0, 0};
    const Vector3<InertialFrame> r1i{1, 0, 0};
    const Vector3<BodyFrame>     r2b{0, 1, 0};
    const Vector3<InertialFrame> r2i{0, 1, 0};

    const auto q = TRIAD::compute(r1b, r1i, r2b, r2i);

    // Should be close to identity
    EXPECT_NEAR(std::abs(q.w()), 1.0, 1e-10);
    EXPECT_NEAR(q.x(), 0.0, 1e-10);
    EXPECT_NEAR(q.y(), 0.0, 1e-10);
    EXPECT_NEAR(q.z(), 0.0, 1e-10);
}

// 90° rotation around Z: body X maps to inertial Y
TEST(TRIAD, KnownRotation90Z) {
    // If attitude is 90° around Z: body_X = inertial_Y, body_Y = -inertial_X
    const Vector3<BodyFrame>     r1b{1, 0, 0};
    const Vector3<InertialFrame> r1i{0, 1, 0};  // body X == inertial Y
    const Vector3<BodyFrame>     r2b{0, 0, 1};
    const Vector3<InertialFrame> r2i{0, 0, 1};  // Z unchanged

    const auto q = TRIAD::compute(r1b, r1i, r2b, r2i);

    // Rotate body X via estimated q and expect inertial Y
    const Vector3<InertialFrame> v = q.rotate(r1b);
    EXPECT_NEAR(v.x(), 0.0, 1e-10);
    EXPECT_NEAR(v.y(), 1.0, 1e-10);
    EXPECT_NEAR(v.z(), 0.0, 1e-10);
}

// Result quaternion should be unit norm
TEST(TRIAD, ResultIsUnitQuaternion) {
    const Vector3<BodyFrame>     r1b{0.6, 0.8, 0};
    const Vector3<InertialFrame> r1i{0.6, 0.8, 0};
    const Vector3<BodyFrame>     r2b{0, 0, 1};
    const Vector3<InertialFrame> r2i{0, 0, 1};

    const auto q = TRIAD::compute(r1b, r1i, r2b, r2i);
    EXPECT_NEAR(q.norm(), 1.0, 1e-12);
}
