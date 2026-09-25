#include <gtest/gtest.h>
#include "FlightSoftware/ADCSManager.h"
#include "Control/ADCSMode.h"
#include "Telemetry/CommandHandler.h"
#include "DataModels/CommandData.h"

using namespace cubesat;

TEST(SafeModeScenario, GyroFaultTriggersSafeMode) {
    FlightLoop::Config cfg;
    cfg.dt = 0.01;
    ADCSManager adcs{cfg};

    // Run a few steps to stabilize
    for (int i = 0; i < 10; ++i)
        adcs.step();

    // Inject gyro fault
    adcs.injectSensorFault(SensorId::GYRO, true);

    adcs.step();

    // Fault is detected on the very next step and forces SAFE_MODE
    EXPECT_TRUE(adcs.faultActive());
    EXPECT_TRUE(adcs.faults().hasFault(FaultType::GYRO_FAILURE));
    EXPECT_EQ(adcs.mode(), ADCSMode::SAFE_MODE);

    // ... and it stays there while the fault is latched
    for (int i = 0; i < 50; ++i)
        adcs.step();
    EXPECT_EQ(adcs.mode(), ADCSMode::SAFE_MODE);
}

TEST(SafeModeScenario, FaultStaysLatchedAfterSensorRecovers) {
    ADCSManager adcs{FlightLoop::Config{}};
    adcs.injectSensorFault(SensorId::GYRO, true);
    adcs.step();
    adcs.injectSensorFault(SensorId::GYRO, false);

    for (int i = 0; i < 10; ++i)
        adcs.step();

    // Latched until ground clears it
    EXPECT_TRUE(adcs.faults().hasFault(FaultType::GYRO_FAILURE));
    EXPECT_EQ(adcs.mode(), ADCSMode::SAFE_MODE);
}

TEST(SafeModeScenario, ResetFaultCommandClearsRecoveredFault) {
    ADCSManager adcs{FlightLoop::Config{}};
    CommandHandler handler{adcs};

    adcs.injectSensorFault(SensorId::MAGNETOMETER, true);
    adcs.step();
    ASSERT_TRUE(adcs.faults().hasFault(FaultType::MAG_FAILURE));

    adcs.injectSensorFault(SensorId::MAGNETOMETER, false);
    CommandPacket pkt;
    pkt.command.id = CommandId::RESET_FAULT;
    ASSERT_TRUE(handler.dispatch(pkt));
    adcs.step();

    EXPECT_FALSE(adcs.faultActive());
}

TEST(SafeModeScenario, ResetFaultReDetectsPersistentFailure) {
    ADCSManager adcs{FlightLoop::Config{}};
    adcs.injectSensorFault(SensorId::MAGNETOMETER, true);
    adcs.step();

    adcs.resetFaults();   // sensor still broken
    adcs.step();

    EXPECT_TRUE(adcs.faults().hasFault(FaultType::MAG_FAILURE));
    EXPECT_EQ(adcs.mode(), ADCSMode::SAFE_MODE);
}

TEST(SafeModeScenario, WheelFailureTriggersSafeMode) {
    ADCSManager adcs{FlightLoop::Config{}};
    adcs.injectWheelFault(2, true);
    adcs.step();

    EXPECT_TRUE(adcs.faults().hasFault(FaultType::WHEEL_FAILURE));
    EXPECT_EQ(adcs.mode(), ADCSMode::SAFE_MODE);
}

TEST(SafeModeScenario, InvalidWheelIndexIsIgnored) {
    ADCSManager adcs{FlightLoop::Config{}};
    adcs.injectWheelFault(-1, true);
    adcs.injectWheelFault(3, true);
    adcs.step();
    EXPECT_FALSE(adcs.faultActive());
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
