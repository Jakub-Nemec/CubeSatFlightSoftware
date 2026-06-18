#include <gtest/gtest.h>
#include "FlightSoftware/FaultManager.h"

using namespace cubesat;

TEST(FaultManager, NoFaultInitially) {
    FaultManager fm;
    EXPECT_FALSE(fm.hasActiveFault());
}

TEST(FaultManager, ReportFaultSetsActive) {
    FaultManager fm;
    fm.reportFault(FaultType::GYRO_FAILURE, 1);
    EXPECT_TRUE(fm.hasActiveFault());
    EXPECT_TRUE(fm.hasFault(FaultType::GYRO_FAILURE));
}

TEST(FaultManager, ClearFaultRemovesActive) {
    FaultManager fm;
    fm.reportFault(FaultType::MAG_FAILURE, 1);
    fm.clearFault(FaultType::MAG_FAILURE);
    EXPECT_FALSE(fm.hasActiveFault());
}

TEST(FaultManager, PrimaryFaultIsFirstReported) {
    FaultManager fm;
    fm.reportFault(FaultType::GYRO_FAILURE, 1);
    fm.reportFault(FaultType::WHEEL_FAILURE, 2);
    EXPECT_EQ(fm.primaryFault(), FaultType::GYRO_FAILURE);
}

TEST(FaultManager, ResetClearsAll) {
    FaultManager fm;
    fm.reportFault(FaultType::GYRO_FAILURE, 1);
    fm.reportFault(FaultType::MAG_FAILURE, 2);
    fm.reset();
    EXPECT_FALSE(fm.hasActiveFault());
}

TEST(FaultManager, MultipleFaultsActive) {
    FaultManager fm;
    fm.reportFault(FaultType::GYRO_FAILURE,    1);
    fm.reportFault(FaultType::WHEEL_SATURATED, 2);
    EXPECT_TRUE(fm.hasFault(FaultType::GYRO_FAILURE));
    EXPECT_TRUE(fm.hasFault(FaultType::WHEEL_SATURATED));
    EXPECT_FALSE(fm.hasFault(FaultType::SUN_FAILURE));
}
