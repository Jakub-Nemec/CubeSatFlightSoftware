#include "SafeMode.h"

namespace cubesat {

bool SafeMode::shouldActivate(const FaultManager& faults) noexcept {
    return faults.hasActiveFault();
}

}  // namespace cubesat
