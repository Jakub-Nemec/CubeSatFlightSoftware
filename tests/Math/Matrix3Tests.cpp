#include <gtest/gtest.h>
#include "Math/Matrix3.h"
#include "Common/Types.h"

using namespace cubesat;

TEST(Matrix3, IdentityMultiply) {
    const Matrix3 I = Matrix3::identity();
    const Matrix3 A{1,2,3, 4,5,6, 7,8,9};
    const Matrix3 R = I * A;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            EXPECT_DOUBLE_EQ(R(r,c), A(r,c));
}

TEST(Matrix3, VectorMultiply) {
    const Matrix3 I = Matrix3::identity();
    const Vector3<InertialFrame> v{1, 2, 3};
    const Vector3<InertialFrame> r = I * v;
    EXPECT_DOUBLE_EQ(r.x(), 1.0);
    EXPECT_DOUBLE_EQ(r.y(), 2.0);
    EXPECT_DOUBLE_EQ(r.z(), 3.0);
}

TEST(Matrix3, Transpose) {
    const Matrix3 A{1,2,3, 4,5,6, 7,8,9};
    const Matrix3 T = A.transpose();
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            EXPECT_DOUBLE_EQ(T(r,c), A(c,r));
}

TEST(Matrix3, Determinant) {
    const Matrix3 I = Matrix3::identity();
    EXPECT_NEAR(I.determinant(), 1.0, 1e-12);
}

TEST(Matrix3, Trace) {
    const Matrix3 I = Matrix3::identity();
    EXPECT_NEAR(I.trace(), 3.0, 1e-12);
}

TEST(Matrix3, InverseProduct) {
    // SPD matrix
    const Matrix3 A{4,1,0, 1,3,0, 0,0,2};
    const Matrix3 inv  = A.inverse();
    const Matrix3 prod = A * inv;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            EXPECT_NEAR(prod(r,c), (r == c ? 1.0 : 0.0), 1e-10);
}

TEST(Matrix3, ScalarMultiply) {
    const Matrix3 I = Matrix3::identity();
    const Matrix3 R = I * 3.0;
    EXPECT_DOUBLE_EQ(R(0,0), 3.0);
    EXPECT_DOUBLE_EQ(R(0,1), 0.0);
}

TEST(Matrix3, TransposeIsOrthogonalForRotation) {
    // Rotation of 90° around Z
    const Matrix3 Rz{0,-1,0, 1,0,0, 0,0,1};
    const Matrix3 prod = Rz * Rz.transpose();
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            EXPECT_NEAR(prod(r,c), (r == c ? 1.0 : 0.0), 1e-14);
}

TEST(Matrix3, SingularInverseIsZeroNotNaN) {
    const Matrix3 s{1, 2, 3,
                    2, 4, 6,
                    0, 0, 1};
    EXPECT_FALSE(s.isInvertible());
    const Matrix3 inv = s.inverse();
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            EXPECT_EQ(inv(i, j), 0.0);
}
