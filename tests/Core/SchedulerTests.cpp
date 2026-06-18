#include <gtest/gtest.h>
#include "Core/Scheduler.h"

using namespace cubesat;

TEST(Scheduler, NoOverrunAtNominalRate) {
    // sim dt = 0.01 s, rate = 100 Hz → exactly nominal
    Scheduler s{100.0, 0.01};
    for (int i = 0; i < 1000; ++i)
        s.tick();
    EXPECT_EQ(s.overrunCount(), 0u);
    EXPECT_EQ(s.tickCount(), 1000u);
}

TEST(Scheduler, SimTimeAccumulates) {
    Scheduler s{100.0, 0.01};
    for (int i = 0; i < 100; ++i)
        s.tick();
    EXPECT_NEAR(s.simTime(), 1.0, 1e-10);
}

TEST(Scheduler, OverrunDetectedWhenSlowStep) {
    // sim dt > expectedDt * 1.1 → overrun
    Scheduler s{100.0, 0.02};  // 100 Hz rate but 20 ms step → 2× slower than 10 ms
    s.tick();
    EXPECT_GT(s.overrunCount(), 0u);
}

TEST(Scheduler, ResetClearsCounters) {
    Scheduler s{100.0, 0.01};
    for (int i = 0; i < 10; ++i) s.tick();
    s.reset();
    EXPECT_EQ(s.tickCount(), 0u);
    EXPECT_EQ(s.overrunCount(), 0u);
}
