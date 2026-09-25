#pragma once

#include <random>
#include <cmath>
#include <cstdint>

namespace cubesat {

// Seedable deterministic RNG — all simulation noise goes through here.
// Same seed ⟹ identical simulation run.
//
// Only the raw std::mt19937_64 output is specified bit-exactly by the C++
// standard; std::normal_distribution / std::uniform_real_distribution are
// implementation-defined and differ between libstdc++ and libc++.  The
// distributions are therefore implemented here, so the noise sequence is the
// same on every standard library.
class Random {
public:
    explicit Random(uint64_t seed = 42) : engine_(seed) {}

    void seed(uint64_t s) {
        engine_.seed(s);
        hasSpare_ = false;
    }

    // Uniform in [0, 1) with 53 bits of randomness.
    double uniform01() {
        return static_cast<double>(engine_() >> 11) * 0x1.0p-53;
    }

    double uniform(double lo, double hi) {
        return lo + (hi - lo) * uniform01();
    }

    // Gaussian via the Marsaglia polar method (generates values in pairs).
    double gaussian(double mean, double stddev) {
        if (hasSpare_) {
            hasSpare_ = false;
            return mean + stddev * spare_;
        }
        double u = 0.0, v = 0.0, s = 0.0;
        do {
            u = 2.0 * uniform01() - 1.0;
            v = 2.0 * uniform01() - 1.0;
            s = u * u + v * v;
        } while (s >= 1.0 || s == 0.0);
        const double f = std::sqrt(-2.0 * std::log(s) / s);
        spare_    = v * f;
        hasSpare_ = true;
        return mean + stddev * (u * f);
    }

    std::mt19937_64& engine() { return engine_; }

private:
    std::mt19937_64 engine_;
    double          spare_{0.0};
    bool            hasSpare_{false};
};

}  // namespace cubesat
