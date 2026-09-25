#include <gtest/gtest.h>
#include "Math/Vector3.h"
#include "Common/Types.h"
#include <cmath>

using namespace cubesat;

// Frame-safe type aliases for tests
using IV = Vector3<InertialFrame>;
using BV = Vector3<BodyFrame>;

TEST(Vector3, DefaultConstructorIsZero) {
    const IV v;
    EXPECT_DOUBLE_EQ(v.x(), 0.0);
    EXPECT_DOUBLE_EQ(v.y(), 0.0);
    EXPECT_DOUBLE_EQ(v.z(), 0.0);
}

TEST(Vector3, AdditionWithinFrame) {
    const IV a{1, 2, 3};
    const IV b{4, 5, 6};
    const IV c = a + b;
    EXPECT_DOUBLE_EQ(c.x(), 5.0);
    EXPECT_DOUBLE_EQ(c.y(), 7.0);
    EXPECT_DOUBLE_EQ(c.z(), 9.0);
}

// The following would be a compile error (different frames — intentional design):
// TEST(Vector3, CrossFrameAdditionFails) { IV a; BV b; auto c = a + b; }

TEST(Vector3, ScalarMultiplication) {
    const IV v{1, 2, 3};
    const IV r = v * 2.0;
    EXPECT_DOUBLE_EQ(r.x(), 2.0);
    EXPECT_DOUBLE_EQ(r.y(), 4.0);
    EXPECT_DOUBLE_EQ(r.z(), 6.0);
}

TEST(Vector3, LeftScalarMultiplication) {
    const IV v{1, 2, 3};
    const IV r = 3.0 * v;
    EXPECT_DOUBLE_EQ(r.x(), 3.0);
}

TEST(Vector3, DotProduct) {
    const IV a{1, 0, 0};
    const IV b{0, 1, 0};
    EXPECT_DOUBLE_EQ(a.dot(b), 0.0);
    EXPECT_DOUBLE_EQ(a.dot(a), 1.0);
}

TEST(Vector3, CrossProduct) {
    const IV x{1, 0, 0};
    const IV y{0, 1, 0};
    const IV z = x.cross(y);
    EXPECT_NEAR(z.x(), 0.0, 1e-15);
    EXPECT_NEAR(z.y(), 0.0, 1e-15);
    EXPECT_NEAR(z.z(), 1.0, 1e-15);
}

TEST(Vector3, Norm) {
    const IV v{3, 4, 0};
    EXPECT_DOUBLE_EQ(v.norm(), 5.0);
}

TEST(Vector3, Normalized) {
    const IV v{3, 4, 0};
    const IV n = v.normalized();
    EXPECT_NEAR(n.norm(), 1.0, 1e-15);
    EXPECT_NEAR(n.x(), 0.6, 1e-15);
    EXPECT_NEAR(n.y(), 0.8, 1e-15);
}

TEST(Vector3, Negation) {
    const IV v{1, -2, 3};
    const IV neg = -v;
    EXPECT_DOUBLE_EQ(neg.x(), -1.0);
    EXPECT_DOUBLE_EQ(neg.y(),  2.0);
    EXPECT_DOUBLE_EQ(neg.z(), -3.0);
}

TEST(Vector3, Subtraction) {
    const IV a{5, 5, 5};
    const IV b{1, 2, 3};
    const IV d = a - b;
    EXPECT_DOUBLE_EQ(d.x(), 4.0);
    EXPECT_DOUBLE_EQ(d.y(), 3.0);
    EXPECT_DOUBLE_EQ(d.z(), 2.0);
}

TEST(Vector3, NormalizedZeroVectorStaysZero) {
    const Vector3<BodyFrame> z{};
    const auto n = z.normalized();
    EXPECT_TRUE(std::isfinite(n.x()));
    EXPECT_EQ(n, z);
}
