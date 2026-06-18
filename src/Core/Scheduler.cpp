#include "Scheduler.h"
#include <cmath>

namespace cubesat {

bool Scheduler::tick() noexcept {
    ++ticks_;
    // Overrun detection: if simDt > expectedDt by >10%, count as overrun.
    // In pure simulation this is always fine; but the check can be
    // used to verify that step() completes within the budgeted slot.
    const bool ok = (simDt_ <= expectedDt_ * 1.1);
    if (!ok) ++overruns_;
    return ok;
}

}  // namespace cubesat
