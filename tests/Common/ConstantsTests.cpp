#include <gtest/gtest.h>
#include "Common/Constants.h"
#include <cmath>

using namespace cubesat;

TEST(Constants, FlightLoopConsistency) {
    EXPECT_NEAR(constants::FLIGHT_LOOP_DT,
                1.0 / constants::FLIGHT_LOOP_HZ, 1e-12);
}

TEST(Constants, MuEarthPositive) {
    EXPECT_GT(constants::MU_EARTH, 0.0);
}

TEST(Constants, REarthInRange) {
    // Earth radius should be ~6.371e6 m
    EXPECT_GT(constants::R_EARTH, 6.0e6);
    EXPECT_LT(constants::R_EARTH, 7.0e6);
}

TEST(Constants, EarthDipoleMomentPositive) {
    EXPECT_GT(constants::EARTH_DIPOLE_MOMENT, 0.0);
}

TEST(Constants, CircularOrbitPeriodFormula) {
    // LEO at 500 km: T = 2π√(r³/μ) ≈ 5676 s
    const double r = constants::R_EARTH + 500e3;
    const double T = 2.0 * M_PI * std::sqrt(r*r*r / constants::MU_EARTH);
    EXPECT_GT(T, 5000.0);
    EXPECT_LT(T, 6500.0);
}
