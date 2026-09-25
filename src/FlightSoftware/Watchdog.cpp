#include "Watchdog.h"

namespace cubesat {

void Watchdog::reportOverrun() noexcept {
    ++consecutive_;
    ++total_;
    if (consecutive_ >= cfg_.maxConsecutiveOverruns)
        fired_ = true;
}

}  // namespace cubesat
