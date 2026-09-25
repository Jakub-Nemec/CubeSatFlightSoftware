#include <gtest/gtest.h>
#include "Core/FlightLoop.h"
#include "Common/Random.h"
#include <cmath>
#include <cstring>

using namespace cubesat;

namespace {

struct MissionOutcome {
    double firstFine{-1.0};     // [s]
    double maxFineError{0.0};   // [deg] true error after 60 s in FINE
    int    modeChanges{0};
    ADCSMode finalMode{ADCSMode::DETUMBLING};
};

// Run until FINE_POINTING has been held for holdAfterFine seconds (or timeout).
MissionOutcome runMission(const FlightLoop::Config& cfg, double timeout, double holdAfterFine) {
    FlightLoop loop{cfg};
    MissionOutcome out;
    ADCSMode prev = loop.mode();
    while (loop.time() < timeout) {
        loop.step();
        if (loop.mode() != prev) { ++out.modeChanges; prev = loop.mode(); }
        if (loop.mode() == ADCSMode::FINE_POINTING) {
            if (out.firstFine < 0.0) out.firstFine = loop.time();
            if (loop.timeInMode() > 60.0)
                out.maxFineError = std::max(out.maxFineError, loop.truePointingErrorDeg());
            if (loop.time() - out.firstFine > holdAfterFine) break;
        }
    }
    out.finalMode = loop.mode();
    return out;
}

}  // namespace

// Default mission: tip-off → DETUMBLING → SAFE → COARSE → FINE, no chatter.
TEST(FullMission, NominalSequenceReachesFinePointing) {
    const auto r = runMission(FlightLoop::Config{}, 2500.0, 600.0);
    EXPECT_GT(r.firstFine, 0.0) << "FINE_POINTING never reached";
    EXPECT_LT(r.firstFine, 2000.0);
    EXPECT_EQ(r.modeChanges, 3) << "mode state machine chattered";
    EXPECT_EQ(r.finalMode, ADCSMode::FINE_POINTING);
    EXPECT_LT(r.maxFineError, 0.25);
}

// Monte Carlo over tip-off rate/axis, initial attitude, target and sensor noise.
TEST(FullMission, MonteCarloRandomInitialConditions) {
    Random r{2024};
    for (int k = 0; k < 3; ++k) {
        FlightLoop::Config c;
        c.rngSeed = 100 + static_cast<uint64_t>(k);
        const Vector3<BodyFrame> axis{r.gaussian(0, 1), r.gaussian(0, 1), r.gaussian(0, 1)};
        c.initialAngularVelocity = axis.normalized() * r.uniform(0.05, 0.17);
        c.initialAttitude = Quaternion<BodyFrame, InertialFrame>{
            r.gaussian(0, 1), r.gaussian(0, 1), r.gaussian(0, 1), r.gaussian(0, 1)}.normalized();
        c.targetAttitude = Quaternion<BodyFrame, InertialFrame>{
            r.gaussian(0, 1), r.gaussian(0, 1), r.gaussian(0, 1), r.gaussian(0, 1)}.normalized();

        const auto out = runMission(c, 4200.0, 300.0);
        SCOPED_TRACE("case " + std::to_string(k));
        EXPECT_GT(out.firstFine, 0.0);
        EXPECT_EQ(out.modeChanges, 3);
        EXPECT_EQ(out.finalMode, ADCSMode::FINE_POINTING);
        EXPECT_LT(out.maxFineError, 0.5);
    }
}

// Same configuration and seed ⇒ bit-identical trajectory; different seed ⇒ different noise.
TEST(FullMission, DeterministicForSameSeed) {
    FlightLoop::Config c;
    c.checkTiming = false;  // wall-clock timing must not influence the run
    FlightLoop a{c}, b{c};
    c.rngSeed = 2;
    FlightLoop other{c};
    for (int i = 0; i < 5000; ++i) { a.step(); b.step(); other.step(); }

    const auto& sa = a.state();
    const auto& sb = b.state();
    EXPECT_EQ(std::memcmp(&sa.attitude, &sb.attitude, sizeof(sa.attitude)), 0);
    EXPECT_EQ(std::memcmp(&sa.angularVelocity, &sb.angularVelocity, sizeof(sa.angularVelocity)), 0);
    EXPECT_EQ(std::memcmp(a.ekfState().P.data(), b.ekfState().P.data(), sizeof(double) * 36), 0);
    EXPECT_NE(std::memcmp(&sa.angularVelocity, &other.state().angularVelocity,
                          sizeof(sa.angularVelocity)), 0);
}

// Momentum dumping: after settling in FINE the stored wheel momentum is
// driven well below the wheel capacity.
TEST(FullMission, MomentumDesaturationKeepsWheelsUnsaturated) {
    FlightLoop loop;
    while (loop.time() < 3000.0) loop.step();
    ASSERT_EQ(loop.mode(), ADCSMode::FINE_POINTING);
    const double hMax = loop.config().rwInertia * loop.config().rwMaxSpeed;
    EXPECT_LT(loop.wheelMomentum().norm(), 0.1 * hMax);
    EXPECT_FALSE(loop.faults().hasFault(FaultType::WHEEL_SATURATED));
}
