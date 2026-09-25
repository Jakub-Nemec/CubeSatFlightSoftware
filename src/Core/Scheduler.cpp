#include "Scheduler.h"

namespace cubesat {

bool Scheduler::tick(double execTime) noexcept {
    ++ticks_;
    totalExec_ += execTime;
    if (execTime > maxExec_) maxExec_ = execTime;

    const bool ok = execTime <= budget_;
    if (!ok) ++overruns_;
    return ok;
}

}  // namespace cubesat
