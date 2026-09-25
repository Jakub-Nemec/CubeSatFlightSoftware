#include <gtest/gtest.h>
#include "FlightSoftware/SafeMode.h"
#include "FlightSoftware/FaultManager.h"

using namespace cubesat;

TEST(SafeMode, NoFaultNoActivation) {
    FaultManager fm;
    EXPECT_FALSE(SafeMode::shouldActivate(fm));
}

TEST(SafeMode, ActivatesOnFault) {
    FaultManager fm;
    fm.reportFault(FaultType::GYRO_FAILURE, 1);
    EXPECT_TRUE(SafeMode::shouldActivate(fm));
}

TEST(SafeMode, ActivateReturnsSafeMode) {
    const ADCSMode result = SafeMode::activate(ADCSMode::FINE_POINTING);
    EXPECT_EQ(result, ADCSMode::SAFE_MODE);
}

TEST(SafeMode, NoActivationAfterFaultCleared) {
    FaultManager fm;
    fm.reportFault(FaultType::GYRO_FAILURE, 1);
    fm.clearFault(FaultType::GYRO_FAILURE);
    EXPECT_FALSE(SafeMode::shouldActivate(fm));
}

TEST(SafeMode, WheelSaturationAloneDoesNotActivate) {
    FaultManager fm;
    fm.reportFault(FaultType::WHEEL_SATURATED, 1);
    EXPECT_TRUE(fm.hasActiveFault());
    EXPECT_FALSE(SafeMode::shouldActivate(fm));
}

TEST(SafeMode, WheelFailureActivates) {
    FaultManager fm;
    fm.reportFault(FaultType::WHEEL_FAILURE, 1);
    EXPECT_TRUE(SafeMode::shouldActivate(fm));
}
