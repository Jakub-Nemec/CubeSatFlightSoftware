#include <gtest/gtest.h>
#include "Common/Random.h"
#include <cmath>

using namespace cubesat;

TEST(Random, SameSeedSameSequence) {
    Random a{123}, b{123};
    for (int i = 0; i < 1000; ++i)
        EXPECT_EQ(a.gaussian(0.0, 1.0), b.gaussian(0.0, 1.0));
}

TEST(Random, ReseedRestartsSequence) {
    Random a{5};
    const double first = a.gaussian(0.0, 1.0);
    (void)a.gaussian(0.0, 1.0);
    (void)a.gaussian(0.0, 1.0);  // leaves a cached spare value behind
    a.seed(5);
    EXPECT_EQ(a.gaussian(0.0, 1.0), first);
}

// The raw mt19937_64 stream is fixed by the standard; the Gaussian built on it
// must therefore give the same values on every platform.
TEST(Random, KnownValuesAreStandardLibraryIndependent) {
    // [rand.predef]: the 10000th output of a default-seeded (5489)
    // std::mt19937_64 is 9981545732273789042 on every conforming library.
    Random r{5489};
    for (int i = 0; i < 9999; ++i) (void)r.engine()();
    EXPECT_DOUBLE_EQ(r.uniform01(), static_cast<double>(9981545732273789042ull >> 11) * 0x1.0p-53);
}

TEST(Random, GaussianMoments) {
    Random r{9};
    const int N = 200000;
    double sum = 0.0, sumSq = 0.0;
    for (int i = 0; i < N; ++i) {
        const double x = r.gaussian(2.0, 3.0);
        sum += x;
        sumSq += x * x;
    }
    const double mean = sum / N;
    const double var  = sumSq / N - mean * mean;
    EXPECT_NEAR(mean, 2.0, 0.03);
    EXPECT_NEAR(std::sqrt(var), 3.0, 0.03);
}

TEST(Random, UniformRange) {
    Random r{3};
    for (int i = 0; i < 10000; ++i) {
        const double x = r.uniform(-1.0, 4.0);
        EXPECT_GE(x, -1.0);
        EXPECT_LT(x, 4.0);
    }
}
