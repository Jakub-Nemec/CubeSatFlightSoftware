#include <gtest/gtest.h>
#include "Environment/OrbitModel.h"
#include "Environment/GravityGradient.h"
#include "Dynamics/InertiaTensor.h"
#include "Common/Constants.h"
#include "Common/Types.h"
#include <cmath>

using namespace cubesat;

// M4 DoD: circular orbit has constant radius and correct period
TEST(OrbitModel, CircularOrbitConstantRadius) {
    const double alt = 500e3;  // 500 km
    OrbitModel orbit = OrbitModel::circular(alt);
    const double r0 = orbit.radius();

    // Integrate for 10 minutes at 10 Hz
    for (int i = 0; i < 6000; ++i)
        orbit.step(0.1);

    const double r1 = orbit.radius();
    EXPECT_NEAR(r1 / r0, 1.0, 1e-5);
}

TEST(OrbitModel, CircularOrbitPeriod) {
    const double alt = 500e3;
    OrbitModel orbit = OrbitModel::circular(alt);
    const double T = orbit.period();

    // Expected: 2π√(r³/μ)
    const double r = constants::R_EARTH + alt;
    const double T_exp = 2.0 * M_PI * std::sqrt(r*r*r / constants::MU_EARTH);
    EXPECT_NEAR(T, T_exp, 1.0);  // within 1 second
}

TEST(OrbitModel, PeriodAfterOneFull) {
    const double alt = 400e3;
    OrbitModel orbit = OrbitModel::circular(alt);
    const double T = orbit.period();
    const double dt = 1.0;
    const int steps = static_cast<int>(T / dt);

    const auto pos0 = orbit.position();
    for (int i = 0; i < steps; ++i)
        orbit.step(dt);

    const auto pos1 = orbit.position();
    // After one period, position should be close to start
    const double dx = (pos1 - pos0).norm();
    EXPECT_LT(dx, 15000.0);  // within 15 km (RK4 drift over one ~5500 s period)
}

TEST(OrbitModel, VelocityMagnitudeCircular) {
    const double alt = 400e3;
    OrbitModel orbit = OrbitModel::circular(alt);
    const double r = orbit.radius();
    const double v = orbit.velocity().norm();
    const double v_exp = std::sqrt(constants::MU_EARTH / r);
    EXPECT_NEAR(v, v_exp, 0.1);  // within 0.1 m/s
}

// M4 DoD: gravity-gradient torque has the correct restoring coefficient
// Linearized pitch torque: τ_y = -3n²(Iz-Ix) * θ_pitch
// Test: small pitch perturbation produces restoring torque with analytical coefficient
TEST(GravityGradient, RestoringTorqueCoefficient) {
    const double alt = 400e3;
    const double r   = constants::R_EARTH + alt;
    const double n   = std::sqrt(constants::MU_EARTH / (r * r * r));

    // Position along +X axis in ECI
    const Vector3<InertialFrame> r_eci{r, 0, 0};

    // Inertia: Iz > Ix → pitch-stable
    const InertiaTensor I = InertiaTensor::diagonal(0.010, 0.012, 0.016);
    const double dIzx = 0.016 - 0.010;  // Iz - Ix

    // Small pitch perturbation θ around body Y
    const double theta = 0.05;  // 2.86°
    // Rotate body by theta around Z (nadir x track = body Z at equilibrium)
    // At equilibrium: body X = nadir, body Y = cross-track, body Z = along-track
    // Pitch about Y: q = cos(θ/2) + sin(θ/2)·ĵ
    const double s = std::sin(theta / 2.0);
    const double c = std::cos(theta / 2.0);
    const Quaternion<BodyFrame, InertialFrame> q_perturbed{c, 0, s, 0};

    const Vector3<BodyFrame> tau = GravityGradient::torque(r_eci, q_perturbed, I);

    // Analytical restoring torque: τ_y ≈ -3n²(Iz-Ix)*θ
    const double tau_y_expected = -3.0 * n * n * dIzx * theta;

    // Torque should be restoring (same sign as analytical prediction)
    EXPECT_LT(tau.y(), 0.0);  // negative → restoring for positive pitch
    EXPECT_NEAR(tau.y(), tau_y_expected, std::abs(tau_y_expected) * 0.1);  // within 10%
}

TEST(OrbitModel, SunDirectionIsUnitAndOnEcliptic) {
    OrbitModel orbit = OrbitModel::circular(400e3);
    for (int i = 0; i < 100; ++i) orbit.step(10.0);
    const auto s = orbit.sunDirectionECI();
    EXPECT_NEAR(s.norm(), 1.0, 1e-12);
    // Ecliptic normal in ECI: (0, −sin ε, cos ε)
    const double eps = 23.44 * constants::DEG2RAD;
    EXPECT_NEAR(s.y() * -std::sin(eps) + s.z() * std::cos(eps), 0.0, 1e-12);
}

TEST(OrbitModel, EclipseFractionMatchesGeometry) {
    // Sun in the orbital plane (β = 0) at 400 km: eclipse ≈ 38 % of the orbit
    OrbitModel orbit = OrbitModel::circular(400e3, 0.0);
    const double T = orbit.period();
    const int N = 2000;
    int shadow = 0;
    for (int i = 0; i < N; ++i) {
        orbit.step(T / N);
        if (orbit.inEclipse()) ++shadow;
    }
    const double frac = static_cast<double>(shadow) / N;
    const double r = constants::R_EARTH + 400e3;
    const double expected = std::asin(constants::R_EARTH / r) / constants::PI;
    EXPECT_NEAR(frac, expected, 0.01);
}

TEST(OrbitModel, NotInEclipseOnSunlitSide) {
    OrbitModel orbit = OrbitModel::circular(400e3);  // starts on +X, Sun on +X
    EXPECT_FALSE(orbit.inEclipse());
}
