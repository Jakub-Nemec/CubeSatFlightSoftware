#include <gtest/gtest.h>
#include "Environment/EarthMagneticField.h"
#include "Common/Types.h"
#include "Math/Vector3.h"
#include "Math/Quaternion.h"
#include <cmath>

using namespace cubesat;

TEST(EarthMagneticField, FieldIsNonZeroAtLEO) {
    const Vector3<InertialFrame> r{7e6, 0, 0};
    const auto q = Quaternion<BodyFrame, InertialFrame>::identity();
    const Vector3<BodyFrame> B = EarthMagneticField::fieldBody(r, q);
    EXPECT_GT(B.norm(), 0.0);
}

TEST(EarthMagneticField, FieldDecreaseWithAltitude) {
    const auto q = Quaternion<BodyFrame, InertialFrame>::identity();
    const Vector3<InertialFrame> r1{7e6, 0, 0};
    const Vector3<InertialFrame> r2{8e6, 0, 0};

    const double B1 = EarthMagneticField::fieldBody(r1, q).norm();
    const double B2 = EarthMagneticField::fieldBody(r2, q).norm();
    // Field drops as ~1/r³
    EXPECT_GT(B1, B2);
}

TEST(EarthMagneticField, FieldInTeslaRange) {
    const Vector3<InertialFrame> r{7e6, 0, 0};
    const auto q = Quaternion<BodyFrame, InertialFrame>::identity();
    const double B = EarthMagneticField::fieldBody(r, q).norm();
    // LEO field: ~1–50 µT
    EXPECT_GT(B, 1e-7);
    EXPECT_LT(B, 1e-3);
}

TEST(EarthMagneticField, ECIFieldNonZero) {
    const Vector3<InertialFrame> r{7e6, 0, 0};
    const double B = EarthMagneticField::fieldECI(r).norm();
    EXPECT_GT(B, 1e-7);
}
