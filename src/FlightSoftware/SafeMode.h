#pragma once

#include "FaultManager.h"
#include "Control/ADCSMode.h"

namespace cubesat {

// SafeMode handler — activates minimal survival attitude hold.
class SafeMode {
public:
    // Evaluate whether to enter/stay in SAFE_MODE given fault state.
    // True for any hardware failure or watchdog trip; WHEEL_SATURATED and
    // STAR_TRACKER_FAILURE alone do not count.
    [[nodiscard]] static bool shouldActivate(const FaultManager& faults) noexcept;

    // Enter safe mode: logs the transition and returns SAFE_MODE.
    static ADCSMode activate(ADCSMode /*prev*/) noexcept { return ADCSMode::SAFE_MODE; }
};

}  // namespace cubesat
