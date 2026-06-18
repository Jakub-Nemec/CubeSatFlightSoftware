#include <gtest/gtest.h>
#include "Core/FlightLoop.h"
#include "Control/ADCSMode.h"
#include <cmath>

using namespace cubesat;

// Run a 10-minute simulation and verify the orbit stays sensible.
TEST(NominalMission, OrbitRadiusStable) {
    FlightLoop::Config cfg;
    cfg.dt = 0.1;  // 10 Hz for speed
    cfg.loopRateHz = 10.0;
    FlightLoop loop{cfg};

    const double r0 = loop.state().position.norm();

    // 10 minutes
    for (int i = 0; i < 6000; ++i)
        loop.step();

    const double r1 = loop.state().position.norm();
    // Orbit radius should stay within 0.1% of initial
    EXPECT_NEAR(r1, r0, r0 * 0.001);
}

TEST(NominalMission, QuaternionNormStaysUnity) {
    FlightLoop::Config cfg;
    cfg.dt = 0.01;
    FlightLoop loop{cfg};

    for (int i = 0; i < 1000; ++i)
        loop.step();

    EXPECT_NEAR(loop.state().attitude.norm(), 1.0, 1e-8);
}

TEST(NominalMission, NoOverrunsAtNominalRate) {
    FlightLoop::Config cfg;
    cfg.dt = 0.01;
    cfg.loopRateHz = 100.0;
    FlightLoop loop{cfg};

    for (int i = 0; i < 100; ++i)
        loop.step();

    EXPECT_EQ(loop.overruns(), 0u);
}
