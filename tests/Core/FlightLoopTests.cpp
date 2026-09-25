#include <gtest/gtest.h>
#include "Core/FlightLoop.h"
#include <cstdlib>
#include <atomic>
#include <new>

using namespace cubesat;

// M10 DoD: flight loop hot path (step()) does not allocate heap memory.
//
// We override ::operator new (and array form) in this translation unit to count
// allocations. A warm-up step() is run first so that any one-time setup
// allocations (e.g., lazy-initialised state) are already done. Then we reset
// the counter and call step() again — it must not allocate.
//
// NOTE: this override is TU-local on platforms with per-TU operator new
// resolution (all major compilers). GTest's own allocations during test setup
// happen before our counter is armed, so they don't affect the result.

namespace {
std::atomic<long> g_alloc_count{0};
bool g_counting{false};
}  // namespace

void* operator new(std::size_t sz) {
    void* p = std::malloc(sz);
    if (!p) throw std::bad_alloc{};
    if (g_counting) g_alloc_count.fetch_add(1, std::memory_order_relaxed);
    return p;
}
void* operator new[](std::size_t sz) {
    return ::operator new(sz);
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

TEST(FlightLoop, StartsInDetumblingMode) {
    FlightLoop loop;
    EXPECT_EQ(loop.mode(), ADCSMode::DETUMBLING);
}

TEST(FlightLoop, StepReturnsTrueAtNominalRate) {
    FlightLoop loop;
    const bool ok = loop.step();
    // At nominal rate, no overrun expected
    EXPECT_TRUE(ok);
}

TEST(FlightLoop, StatePositionNonZero) {
    FlightLoop loop;
    loop.step();
    // Orbit is initialized at LEO — position should be ~7e6 m
    EXPECT_GT(loop.state().position.norm(), 1e6);
}

TEST(FlightLoop, RunNStepsDoesNotCrash) {
    FlightLoop loop;
    EXPECT_NO_THROW(loop.run(100));
}

TEST(FlightLoop, OverrunCounterInitiallyZero) {
    FlightLoop loop;
    EXPECT_EQ(loop.overruns(), 0u);
}

TEST(FlightLoop, FaultInjectionDoesNotCrash) {
    FlightLoop loop;
    loop.injectGyroFault(true);
    EXPECT_NO_THROW(loop.run(10));
    loop.injectGyroFault(false);
}

// M10 DoD: step() must not heap-allocate on the hot path
TEST(FlightLoop, StepDoesNotAllocateHeap) {
    FlightLoop loop;
    // Warm-up: let any one-time allocations happen before we start counting
    loop.run(10);

    g_alloc_count.store(0);
    g_counting = true;
    loop.step();
    g_counting = false;
    const long allocs = g_alloc_count.load();

    EXPECT_EQ(allocs, 0L) << "step() made " << allocs << " heap allocation(s)";
}

// A step budget far below the real execution time makes every step overrun;
// after maxConsecutiveOverruns the watchdog fires and forces SAFE_MODE.
TEST(FlightLoop, WatchdogTripsOnRepeatedOverruns) {
    FlightLoop::Config cfg;
    cfg.loopRateHz = 1e12;  // 1 ps budget
    cfg.watchdog.maxConsecutiveOverruns = 3;
    FlightLoop loop{cfg};

    loop.run(2);
    EXPECT_EQ(loop.overruns(), 2u);
    EXPECT_FALSE(loop.faults().hasFault(FaultType::WATCHDOG));
    loop.run(1);
    EXPECT_TRUE(loop.faults().hasFault(FaultType::WATCHDOG));
    loop.step();
    EXPECT_EQ(loop.mode(), ADCSMode::SAFE_MODE);
}

TEST(FlightLoop, TimingCheckCanBeDisabled) {
    FlightLoop::Config cfg;
    cfg.loopRateHz = 1e12;
    cfg.checkTiming = false;
    FlightLoop loop{cfg};
    loop.run(20);
    EXPECT_EQ(loop.overruns(), 0u);
}

TEST(FlightLoop, DisabledWheelIsNotAFailure) {
    FlightLoop loop;
    ASSERT_TRUE(loop.setActuatorEnabled(0, false));
    loop.injectRWFault(0, true);
    loop.run(5);
    EXPECT_FALSE(loop.faults().hasFault(FaultType::WHEEL_FAILURE));
}

TEST(FlightLoop, CommandModeResetsModeTimer) {
    FlightLoop loop;
    loop.run(100);
    EXPECT_GT(loop.timeInMode(), 0.5);
    loop.commandMode(ADCSMode::SAFE_MODE);
    EXPECT_EQ(loop.mode(), ADCSMode::SAFE_MODE);
    EXPECT_DOUBLE_EQ(loop.timeInMode(), 0.0);
}

TEST(FlightLoop, StarTrackerFailureDoesNotForceSafeMode) {
    FlightLoop loop;
    loop.injectSensorFault(SensorId::STAR_TRACKER, true);
    loop.step();
    EXPECT_TRUE(loop.faults().hasFault(FaultType::STAR_TRACKER_FAILURE));
    EXPECT_FALSE(loop.faultActive());
}

TEST(FlightLoop, EclipseIsReachedWithinOneOrbit) {
    FlightLoop::Config cfg;
    cfg.dt = 1.0;               // coarse steps are fine for geometry
    cfg.loopRateHz = 1.0;
    cfg.checkTiming = false;
    FlightLoop loop{cfg};
    bool sawEclipse = false, sawSun = false;
    for (int i = 0; i < 5600; ++i) {
        loop.step();
        (loop.inEclipse() ? sawEclipse : sawSun) = true;
    }
    EXPECT_TRUE(sawEclipse);
    EXPECT_TRUE(sawSun);
}
