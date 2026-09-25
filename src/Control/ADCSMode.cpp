#include "ADCSMode.h"
#include <cstring>

namespace cubesat {

ADCSMode transitionMode(ADCSMode current, const ModeConditions& cond,
                        const ModeThresholds& thr) noexcept {
    // Fault → Safe Mode (highest priority)
    if (cond.faultActive) return ADCSMode::SAFE_MODE;

    const bool dwelled = cond.timeInModeS >= thr.minDwellS;
    const bool slow    = cond.angularVelocityNorm < thr.detumbleExitRate;
    const bool tumbling = cond.angularVelocityNorm > thr.detumbleEntryRate;

    switch (current) {
    case ADCSMode::DETUMBLING:
        if (slow && dwelled) return ADCSMode::SAFE_MODE;
        return ADCSMode::DETUMBLING;

    case ADCSMode::SAFE_MODE:
        if (tumbling) return ADCSMode::DETUMBLING;
        if (cond.estimatorConverged && slow && dwelled)
            return ADCSMode::COARSE_POINTING;
        return ADCSMode::SAFE_MODE;

    case ADCSMode::COARSE_POINTING:
        // Lost the attitude solution or started tumbling: back to safe mode
        if (!cond.estimatorConverged || tumbling) return ADCSMode::SAFE_MODE;
        if (dwelled &&
            cond.attitudeErrorDeg < thr.fineEntryDeg &&
            cond.angularVelocityNorm < thr.fineEntryRate)
            return ADCSMode::FINE_POINTING;
        return ADCSMode::COARSE_POINTING;

    case ADCSMode::FINE_POINTING:
        if (!cond.estimatorConverged || tumbling) return ADCSMode::SAFE_MODE;
        if (cond.attitudeErrorDeg > thr.fineExitDeg)
            return ADCSMode::COARSE_POINTING;
        return ADCSMode::FINE_POINTING;
    }
    return ADCSMode::SAFE_MODE;
}

const char* adcsModeToString(ADCSMode m) noexcept {
    switch (m) {
    case ADCSMode::DETUMBLING:      return "DETUMBLING";
    case ADCSMode::SAFE_MODE:       return "SAFE_MODE";
    case ADCSMode::COARSE_POINTING: return "COARSE_POINTING";
    case ADCSMode::FINE_POINTING:   return "FINE_POINTING";
    }
    return "UNKNOWN";
}

bool adcsModeFromString(const char* name, ADCSMode& out) noexcept {
    if (name == nullptr) return false;
    for (int i = 0; i < ADCS_MODE_COUNT; ++i) {
        const auto m = static_cast<ADCSMode>(i);
        if (std::strcmp(name, adcsModeToString(m)) == 0) {
            out = m;
            return true;
        }
    }
    return false;
}

}  // namespace cubesat
