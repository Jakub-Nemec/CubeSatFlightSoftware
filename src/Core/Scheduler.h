#pragma once

#include <cstdint>

namespace cubesat {

// Fixed-rate scheduler for the flight loop.
//
// Simulation time is virtual (advanced by simDt per tick), but each tick is
// given the measured wall-clock execution time of the step.  A step that takes
// longer than its budget (1 / rateHz) is an overrun: on real hardware it would
// have missed the next loop deadline.
class Scheduler {
public:
    explicit Scheduler(double rateHz, double simDt) noexcept
        : simDt_(simDt), budget_(1.0 / rateHz) {}

    // Record one executed step that took execTime [s] of wall-clock time.
    // Returns false if the step overran its budget.
    bool tick(double execTime) noexcept;

    // Number of overruns detected since last reset.
    [[nodiscard]] uint64_t overrunCount() const noexcept { return overruns_; }

    // Total ticks executed.
    [[nodiscard]] uint64_t tickCount() const noexcept { return ticks_; }

    // Simulation time elapsed [s].
    [[nodiscard]] double simTime() const noexcept { return simDt_ * static_cast<double>(ticks_); }

    // Per-step time budget [s].
    [[nodiscard]] double budget() const noexcept { return budget_; }

    // Longest measured step execution time [s].
    [[nodiscard]] double maxExecTime() const noexcept { return maxExec_; }

    // Mean measured step execution time [s].
    [[nodiscard]] double meanExecTime() const noexcept {
        return ticks_ ? totalExec_ / static_cast<double>(ticks_) : 0.0;
    }

    void reset() noexcept { ticks_ = 0; overruns_ = 0; maxExec_ = 0.0; totalExec_ = 0.0; }

private:
    double   simDt_;
    double   budget_;
    uint64_t ticks_{0};
    uint64_t overruns_{0};
    double   maxExec_{0.0};
    double   totalExec_{0.0};
};

}  // namespace cubesat
