#include <gtest/gtest.h>
#include "Core/Scheduler.h"

using namespace cubesat;

TEST(Scheduler, NoOverrunWithinBudget) {
    Scheduler s{100.0, 0.01};  // 10 ms budget
    for (int i = 0; i < 1000; ++i)
        EXPECT_TRUE(s.tick(0.001));
    EXPECT_EQ(s.overrunCount(), 0u);
    EXPECT_EQ(s.tickCount(), 1000u);
}

TEST(Scheduler, SimTimeAccumulates) {
    Scheduler s{100.0, 0.01};
    for (int i = 0; i < 100; ++i)
        s.tick(0.0);
    EXPECT_NEAR(s.simTime(), 1.0, 1e-10);
}

TEST(Scheduler, OverrunDetectedWhenStepExceedsBudget) {
    Scheduler s{100.0, 0.01};
    EXPECT_FALSE(s.tick(0.02));  // 20 ms > 10 ms budget
    EXPECT_EQ(s.overrunCount(), 1u);
}

TEST(Scheduler, TracksExecutionTimeStatistics) {
    Scheduler s{100.0, 0.01};
    s.tick(0.001);
    s.tick(0.003);
    EXPECT_DOUBLE_EQ(s.maxExecTime(), 0.003);
    EXPECT_DOUBLE_EQ(s.meanExecTime(), 0.002);
    EXPECT_DOUBLE_EQ(s.budget(), 0.01);
}

TEST(Scheduler, ResetClearsCounters) {
    Scheduler s{100.0, 0.01};
    for (int i = 0; i < 10; ++i) s.tick(0.05);
    s.reset();
    EXPECT_EQ(s.tickCount(), 0u);
    EXPECT_EQ(s.overrunCount(), 0u);
    EXPECT_DOUBLE_EQ(s.maxExecTime(), 0.0);
}
