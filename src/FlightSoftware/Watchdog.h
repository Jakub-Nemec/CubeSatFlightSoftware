#pragma once

#include <cstdint>

namespace cubesat {

// Software watchdog — fires after too many consecutive flight-loop overruns.
//
// Each tick the flight loop either pets the watchdog (step finished within its
// budget) or reports an overrun.  A single late step is tolerated; a run of
// maxConsecutiveOverruns late steps means the loop can no longer keep its
// deadlines and the watchdog fires.  Once fired it stays fired until reset().
class Watchdog {
public:
    struct Config {
        uint32_t maxConsecutiveOverruns{5};
    };

    Watchdog() : cfg_({}) {}
    explicit Watchdog(Config cfg) : cfg_(cfg) {}

    // Pet the watchdog after a step that met its deadline.
    void pet() noexcept { consecutive_ = 0; }

    // Report a step that overran its deadline.
    void reportOverrun() noexcept;

    [[nodiscard]] bool     hasFired()            const noexcept { return fired_; }
    [[nodiscard]] uint32_t consecutiveOverruns() const noexcept { return consecutive_; }
    [[nodiscard]] uint32_t totalOverruns()       const noexcept { return total_; }

    void reset() noexcept { consecutive_ = 0; total_ = 0; fired_ = false; }

private:
    Config   cfg_;
    uint32_t consecutive_{0};
    uint32_t total_{0};
    bool     fired_{false};
};

}  // namespace cubesat
