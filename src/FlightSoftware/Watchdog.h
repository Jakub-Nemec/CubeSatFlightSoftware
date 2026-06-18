#pragma once

#include <cstdint>

namespace cubesat {

// Software watchdog — detects flight-loop overruns and missed ticks.
class Watchdog {
public:
    struct Config {
        uint32_t maxOverruns{5};    // consecutive overruns before reporting failure
        uint32_t timeoutTicks{200}; // missed ticks before watchdog fires
    };

    Watchdog() : cfg_({}) {}
    explicit Watchdog(Config cfg) : cfg_(cfg) {}

    // Pet the watchdog each successful tick.
    void pet() noexcept;

    // Report an overrun to the watchdog.
    void reportOverrun() noexcept;

    [[nodiscard]] bool hasFired()           const noexcept { return fired_; }
    [[nodiscard]] uint32_t consecutiveOverruns() const noexcept { return consecutive_; }
    [[nodiscard]] uint32_t missedTicks()    const noexcept { return missed_; }

    void reset() noexcept { consecutive_ = 0; missed_ = 0; fired_ = false; lastPetTick_ = 0; }

private:
    Config   cfg_;
    uint32_t consecutive_{0};
    uint32_t missed_{0};
    uint32_t lastPetTick_{0};
    uint32_t currentTick_{0};
    bool     fired_{false};
};

}  // namespace cubesat
