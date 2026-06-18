#include "Watchdog.h"

namespace cubesat {

void Watchdog::pet() noexcept {
    ++currentTick_;
    const uint32_t gap = currentTick_ - lastPetTick_;
    if (gap > cfg_.timeoutTicks) {
        missed_ += gap - 1;
        fired_ = true;
    }
    lastPetTick_ = currentTick_;
    consecutive_ = 0;
}

void Watchdog::reportOverrun() noexcept {
    ++consecutive_;
    if (consecutive_ >= cfg_.maxOverruns)
        fired_ = true;
}

}  // namespace cubesat
