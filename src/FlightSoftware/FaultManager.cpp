#include "FaultManager.h"
#include <cstddef>

namespace cubesat {

static int faultIndex(FaultType t) {
    return static_cast<int>(t) - 1;  // NONE has no slot
}

void FaultManager::reportFault(FaultType t, uint32_t tick) {
    if (t == FaultType::NONE) return;
    const int idx = faultIndex(t);
    if (idx < 0 || idx >= MAX_FAULTS) return;
    auto& f = faults_[static_cast<std::size_t>(idx)];
    if (!f.active) {
        f.firstDetectedTick = tick;
        f.type = t;
        f.active = true;
    }
    f.lastDetectedTick = tick;
}

void FaultManager::clearFault(FaultType t) {
    if (t == FaultType::NONE) return;
    const int idx = faultIndex(t);
    if (idx >= 0 && idx < MAX_FAULTS)
        faults_[static_cast<std::size_t>(idx)] = {};
}

bool FaultManager::hasActiveFault() const noexcept {
    for (const auto& f : faults_)
        if (f.active) return true;
    return false;
}

bool FaultManager::hasFault(FaultType t) const noexcept {
    if (t == FaultType::NONE) return false;
    const int idx = faultIndex(t);
    return (idx >= 0 && idx < MAX_FAULTS) && faults_[static_cast<std::size_t>(idx)].active;
}

FaultType FaultManager::primaryFault() const noexcept {
    for (const auto& f : faults_)
        if (f.active) return f.type;
    return FaultType::NONE;
}

uint8_t FaultManager::activeFaultMask() const noexcept {
    uint8_t mask = 0;
    for (std::size_t i = 0; i < faults_.size(); ++i)
        if (faults_[i].active) mask |= static_cast<uint8_t>(1u << i);
    return mask;
}

void FaultManager::reset() noexcept {
    for (auto& f : faults_) f = {};
}

}  // namespace cubesat
