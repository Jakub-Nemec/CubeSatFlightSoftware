#include <gtest/gtest.h>
#include "FlightSoftware/Watchdog.h"

using namespace cubesat;

TEST(Watchdog, DoesNotFireInitially) {
    Watchdog wd;
    EXPECT_FALSE(wd.hasFired());
}

TEST(Watchdog, FiresAfterConsecutiveOverruns) {
    Watchdog wd{Watchdog::Config{3}};
    wd.reportOverrun();
    wd.reportOverrun();
    EXPECT_FALSE(wd.hasFired());
    wd.reportOverrun();
    EXPECT_TRUE(wd.hasFired());
}

TEST(Watchdog, PetResetsConsecutiveCount) {
    Watchdog wd{Watchdog::Config{3}};
    wd.reportOverrun();
    wd.reportOverrun();
    wd.pet();
    wd.reportOverrun();
    wd.reportOverrun();
    EXPECT_FALSE(wd.hasFired());
    EXPECT_EQ(wd.totalOverruns(), 4u);
}

TEST(Watchdog, StaysFiredUntilReset) {
    Watchdog wd{Watchdog::Config{1}};
    wd.reportOverrun();
    wd.pet();
    EXPECT_TRUE(wd.hasFired());
    wd.reset();
    EXPECT_FALSE(wd.hasFired());
    EXPECT_EQ(wd.totalOverruns(), 0u);
}
