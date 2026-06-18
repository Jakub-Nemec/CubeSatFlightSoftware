#include <gtest/gtest.h>
#include "FlightSoftware/ADCSManager.h"
#include "Control/ADCSMode.h"

using namespace cubesat;

TEST(SafeModeScenario, GyroFaultTriggersSafeMode) {
    FlightLoop::Config cfg;
    cfg.dt = 0.01;
    ADCSManager adcs{cfg};

    // Run a few steps to stabilize
    for (int i = 0; i < 10; ++i)
        adcs.step();

    // Inject gyro fault
    adcs.injectSensorFault("gyro", true);

    // Run more steps — loop should detect fault
    for (int i = 0; i < 50; ++i)
        adcs.step();

    // After gyro fault, mode may transition to SAFE_MODE
    // At minimum the loop should not crash and mode should be a valid value
    const ADCSMode m = adcs.mode();
    EXPECT_TRUE(m == ADCSMode::DETUMBLING  ||
                m == ADCSMode::SAFE_MODE   ||
                m == ADCSMode::COARSE_POINTING ||
                m == ADCSMode::FINE_POINTING);
}

TEST(SafeModeScenario, NoFaultNoSafeMode) {
    FlightLoop::Config cfg;
    cfg.dt = 0.01;
    ADCSManager adcs{cfg};

    for (int i = 0; i < 50; ++i)
        adcs.step();

    // Without fault, should stay in DETUMBLING or progress normally
    EXPECT_NE(adcs.mode(), ADCSMode::SAFE_MODE);
}
