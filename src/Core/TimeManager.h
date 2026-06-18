#pragma once

#include <cmath>

namespace cubesat {

// Simple mission-elapsed-time tracker.
class TimeManager {
public:
    explicit TimeManager(double dt) noexcept : dt_(dt) {}

    void step() noexcept { t_ += dt_; }

    [[nodiscard]] double elapsed()    const noexcept { return t_; }
    [[nodiscard]] double stepSize()   const noexcept { return dt_; }
    [[nodiscard]] double orbitPhase(double period) const noexcept {
        return (period > 0.0) ? std::fmod(t_, period) / period : 0.0;
    }

    void reset() noexcept { t_ = 0.0; }

private:
    double dt_;
    double t_{0.0};
};

}  // namespace cubesat
