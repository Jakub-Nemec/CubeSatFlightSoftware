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

TEST(EarthMagneticField, EquatorFieldPointsNorth) {
    // Axial dipole: at the equator B is parallel to +Z (geographic north)
    const auto p = EarthMagneticField::axialDipole();
    const Vector3<InertialFrame> r{7e6, 0, 0};
    const auto B = EarthMagneticField::fieldECI(r, 0.0, p);
    EXPECT_GT(B.z(), 0.0);
    EXPECT_NEAR(B.x(), 0.0, 1e-15);
    EXPECT_NEAR(B.y(), 0.0, 1e-15);
}

TEST(EarthMagneticField, PoleFieldIsTwiceEquatorField) {
    const auto p = EarthMagneticField::axialDipole();
    const double Beq   = EarthMagneticField::fieldECI({7e6, 0, 0}, 0.0, p).norm();
    const double Bpole = EarthMagneticField::fieldECI({0, 0, 7e6}, 0.0, p).norm();
    EXPECT_NEAR(Bpole / Beq, 2.0, 1e-12);
}

TEST(EarthMagneticField, SurfaceFieldMatchesEarth) {
    // |B| at the magnetic equator on the surface ≈ 30 µT
    const auto p = EarthMagneticField::axialDipole();
    const double B = EarthMagneticField::fieldECI({constants::R_EARTH, 0, 0}, 0.0, p).norm();
    EXPECT_NEAR(B, 3.1e-5, 0.2e-5);
}

TEST(EarthMagneticField, DipoleIsTilted) {
    const auto n = EarthMagneticField::northPoleECI(0.0);
    const double tiltDeg = std::acos(n.z()) * constants::RAD2DEG;
    EXPECT_NEAR(tiltDeg, 9.35, 0.05);
}

TEST(EarthMagneticField, TiltedFieldRotatesWithEarth) {
    const Vector3<InertialFrame> r{7e6, 0, 0};
    const auto B0 = EarthMagneticField::fieldECI(r, 0.0);
    const auto B6h = EarthMagneticField::fieldECI(r, 6.0 * 3600.0);
    EXPECT_GT((B6h - B0).norm(), 0.05 * B0.norm());

    // One sidereal day later the field is back where it started
    const double sidereal = constants::TWO_PI / constants::OMEGA_EARTH;
    const auto B1d = EarthMagneticField::fieldECI(r, sidereal);
    EXPECT_NEAR((B1d - B0).norm(), 0.0, 1e-12 * B0.norm() + 1e-18);
}
