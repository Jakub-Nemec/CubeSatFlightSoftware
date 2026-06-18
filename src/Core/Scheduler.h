#pragma once

#include <cstdint>
#include <chrono>

namespace cubesat {

// Fixed-rate scheduler for the flight loop.
// Tracks expected ticks vs. actual ticks and detects overruns.
// In simulation, time is virtual (not wall-clock).
class Scheduler {
public:
    explicit Scheduler(double rateHz, double simDt) noexcept
        : rateHz_(rateHz), simDt_(simDt), expectedDt_(1.0/rateHz) {}

    // Called each simulation step.  Returns false if an overrun is detected.
    bool tick() noexcept;

    // Number of overruns detected since last reset.
    [[nodiscard]] uint64_t overrunCount() const noexcept { return overruns_; }

    // Total ticks executed.
    [[nodiscard]] uint64_t tickCount() const noexcept { return ticks_; }

    // Simulation time elapsed [s].
    [[nodiscard]] double simTime() const noexcept { return simDt_ * static_cast<double>(ticks_); }

    void reset() noexcept { ticks_ = 0; overruns_ = 0; }

private:
    double   rateHz_;
    double   simDt_;
    double   expectedDt_;
    uint64_t ticks_{0};
    uint64_t overruns_{0};
};

}  // namespace cubesat
