#include <gtest/gtest.h>
#include "Control/ADCSMode.h"

using namespace cubesat;

namespace {
ModeConditions calm(double timeInMode = 100.0) {
    ModeConditions c;
    c.angularVelocityNorm = 0.001;
    c.attitudeErrorDeg    = 0.5;
    c.timeInModeS         = timeInMode;
    c.estimatorConverged  = true;
    return c;
}
}  // namespace

TEST(ADCSMode, FaultAlwaysForcesSafeMode) {
    auto c = calm();
    c.faultActive = true;
    for (int m = 0; m < ADCS_MODE_COUNT; ++m)
        EXPECT_EQ(transitionMode(static_cast<ADCSMode>(m), c), ADCSMode::SAFE_MODE);
}

TEST(ADCSMode, NominalForwardSequence) {
    const auto c = calm();
    EXPECT_EQ(transitionMode(ADCSMode::DETUMBLING, c),      ADCSMode::SAFE_MODE);
    EXPECT_EQ(transitionMode(ADCSMode::SAFE_MODE, c),       ADCSMode::COARSE_POINTING);
    EXPECT_EQ(transitionMode(ADCSMode::COARSE_POINTING, c), ADCSMode::FINE_POINTING);
    EXPECT_EQ(transitionMode(ADCSMode::FINE_POINTING, c),   ADCSMode::FINE_POINTING);
}

TEST(ADCSMode, DwellTimeBlocksForwardTransitions) {
    const ModeThresholds thr;
    const auto c = calm(thr.minDwellS - 0.1);
    EXPECT_EQ(transitionMode(ADCSMode::DETUMBLING, c),      ADCSMode::DETUMBLING);
    EXPECT_EQ(transitionMode(ADCSMode::SAFE_MODE, c),       ADCSMode::SAFE_MODE);
    EXPECT_EQ(transitionMode(ADCSMode::COARSE_POINTING, c), ADCSMode::COARSE_POINTING);
}

TEST(ADCSMode, DetumbleHysteresis) {
    const ModeThresholds thr;
    auto c = calm();
    // Between exit and entry thresholds: neither leaves DETUMBLING nor re-enters it
    c.angularVelocityNorm = 0.5 * (thr.detumbleExitRate + thr.detumbleEntryRate);
    EXPECT_EQ(transitionMode(ADCSMode::DETUMBLING, c), ADCSMode::DETUMBLING);
    EXPECT_EQ(transitionMode(ADCSMode::SAFE_MODE, c),  ADCSMode::SAFE_MODE);
    // Above the entry threshold SAFE_MODE goes back to DETUMBLING
    c.angularVelocityNorm = thr.detumbleEntryRate * 1.01;
    EXPECT_EQ(transitionMode(ADCSMode::SAFE_MODE, c),  ADCSMode::DETUMBLING);
}

TEST(ADCSMode, FinePointingHysteresis) {
    const ModeThresholds thr;
    auto c = calm();
    c.attitudeErrorDeg = 0.5 * (thr.fineEntryDeg + thr.fineExitDeg);
    EXPECT_EQ(transitionMode(ADCSMode::COARSE_POINTING, c), ADCSMode::COARSE_POINTING);
    EXPECT_EQ(transitionMode(ADCSMode::FINE_POINTING, c),   ADCSMode::FINE_POINTING);
    c.attitudeErrorDeg = thr.fineExitDeg * 1.01;
    EXPECT_EQ(transitionMode(ADCSMode::FINE_POINTING, c),   ADCSMode::COARSE_POINTING);
}

TEST(ADCSMode, FineRequiresLowRate) {
    const ModeThresholds thr;
    auto c = calm();
    c.angularVelocityNorm = thr.fineEntryRate * 2.0;
    EXPECT_EQ(transitionMode(ADCSMode::COARSE_POINTING, c), ADCSMode::COARSE_POINTING);
}

TEST(ADCSMode, LostEstimatorFallsBackToSafeMode) {
    auto c = calm();
    c.estimatorConverged = false;
    EXPECT_EQ(transitionMode(ADCSMode::COARSE_POINTING, c), ADCSMode::SAFE_MODE);
    EXPECT_EQ(transitionMode(ADCSMode::FINE_POINTING, c),   ADCSMode::SAFE_MODE);
    EXPECT_EQ(transitionMode(ADCSMode::SAFE_MODE, c),       ADCSMode::SAFE_MODE);
}

TEST(ADCSMode, StringRoundTrip) {
    for (int m = 0; m < ADCS_MODE_COUNT; ++m) {
        ADCSMode out{};
        const auto mode = static_cast<ADCSMode>(m);
        ASSERT_TRUE(adcsModeFromString(adcsModeToString(mode), out));
        EXPECT_EQ(out, mode);
    }
    ADCSMode out{};
    EXPECT_FALSE(adcsModeFromString("FINE", out));
    EXPECT_FALSE(adcsModeFromString(nullptr, out));
}
