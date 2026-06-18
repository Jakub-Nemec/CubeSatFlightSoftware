#include <gtest/gtest.h>
#include "FlightSoftware/ADCSManager.h"
#include "Control/ADCSMode.h"

using namespace cubesat;

TEST(WheelFailureScenario, WheelFaultDoesNotCrash) {
    FlightLoop::Config cfg;
    cfg.dt = 0.01;
    ADCSManager adcs{cfg};

    // Run a few steps
    for (int i = 0; i < 20; ++i)
        adcs.step();

    // Inject wheel fault on axis 0
    adcs.injectWheelFault(0, true);

    // Should continue running
    for (int i = 0; i < 100; ++i)
        EXPECT_NO_THROW(adcs.step());
}

TEST(WheelFailureScenario, StateRemainsFinite) {
    FlightLoop::Config cfg;
    cfg.dt = 0.01;
    ADCSManager adcs{cfg};

    adcs.injectWheelFault(1, true);

    for (int i = 0; i < 200; ++i)
        adcs.step();

    const auto& s = adcs.state();
    EXPECT_TRUE(std::isfinite(s.angularVelocity.norm()));
    EXPECT_TRUE(std::isfinite(s.attitude.norm()));
}

TEST(WheelFailureScenario, TicksIncrement) {
    FlightLoop::Config cfg;
    ADCSManager adcs{cfg};

    const uint64_t t0 = adcs.ticks();
    for (int i = 0; i < 10; ++i)
        adcs.step();
    EXPECT_EQ(adcs.ticks(), t0 + 10u);
}
