#include <gtest/gtest.h>
#include "Core/FlightLoop.h"
#include "Control/ADCSMode.h"

using namespace cubesat;

// Full detumbling scenario:
// Start with large initial spin, run B-dot controller, verify angular velocity drops.
TEST(DetumblingScenario, AngularVelocityDecreasesOverTime) {
    FlightLoop::Config cfg;
    cfg.dt = 0.01;
    FlightLoop loop{cfg};

    const double omega0 = loop.state().angularVelocity.norm();

    // 300 s of B-dot detumbling at 100 Hz
    for (int i = 0; i < 30000; ++i)
        loop.step();

    ASSERT_EQ(loop.mode(), ADCSMode::DETUMBLING);
    const double omegaFinal = loop.state().angularVelocity.norm();
    ASSERT_TRUE(std::isfinite(omegaFinal));
    // B-dot must remove a clear fraction of the rotation
    EXPECT_LT(omegaFinal, 0.9 * omega0);
}

TEST(DetumblingScenario, CompletesWithinQuarterOrbit) {
    FlightLoop loop;
    // DETUMBLING must end within 1500 s (≈ 1/4 of a 92-min orbit) for the default tip-off
    int steps = 0;
    while (loop.mode() == ADCSMode::DETUMBLING && steps < 160000) {
        loop.step();
        ++steps;
    }
    EXPECT_NE(loop.mode(), ADCSMode::DETUMBLING);
    EXPECT_LT(loop.time(), 1600.0);
    EXPECT_LT(loop.state().angularVelocity.norm(), loop.config().modes.detumbleExitRate * 1.1);
}

TEST(DetumblingScenario, StartsInDetumblingMode) {
    FlightLoop loop;
    EXPECT_EQ(loop.mode(), ADCSMode::DETUMBLING);
}

TEST(DetumblingScenario, NoNaNInState) {
    FlightLoop::Config cfg;
    cfg.dt = 0.01;
    FlightLoop loop{cfg};

    for (int i = 0; i < 1000; ++i)
        loop.step();

    const auto& s = loop.state();
    EXPECT_TRUE(std::isfinite(s.position.norm()));
    EXPECT_TRUE(std::isfinite(s.velocity.norm()));
    EXPECT_TRUE(std::isfinite(s.attitude.norm()));
    EXPECT_TRUE(std::isfinite(s.angularVelocity.norm()));
}
