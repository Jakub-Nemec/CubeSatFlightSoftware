#pragma once

#include <random>
#include <cstdint>

namespace cubesat {

// Seedable deterministic RNG — all simulation noise goes through here.
// Same seed ⟹ bit-identical simulation run.
class Random {
public:
    explicit Random(uint64_t seed = 42) : engine_(seed) {}

    void seed(uint64_t s) { engine_.seed(s); }

    double gaussian(double mean, double stddev) {
        std::normal_distribution<double> dist(mean, stddev);
        return dist(engine_);
    }

    double uniform(double lo, double hi) {
        std::uniform_real_distribution<double> dist(lo, hi);
        return dist(engine_);
    }

    std::mt19937_64& engine() { return engine_; }

private:
    std::mt19937_64 engine_;
};

}  // namespace cubesat
