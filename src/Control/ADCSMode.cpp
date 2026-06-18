#include "ADCSMode.h"
#include <cmath>

namespace cubesat {

ADCSMode transitionMode(ADCSMode current, const ModeConditions& cond) noexcept {
    // Fault → Safe Mode (highest priority)
    if (cond.faultActive) return ADCSMode::SAFE_MODE;

    switch (current) {
    case ADCSMode::DETUMBLING:
        if (cond.angularVelocityNorm < ModeConditions::DETUMBLE_THRESHOLD)
            return ADCSMode::SAFE_MODE;
        return ADCSMode::DETUMBLING;

    case ADCSMode::SAFE_MODE:
        if (cond.estimatorConverged &&
            cond.angularVelocityNorm < ModeConditions::DETUMBLE_THRESHOLD)
            return ADCSMode::COARSE_POINTING;
        return ADCSMode::SAFE_MODE;

    case ADCSMode::COARSE_POINTING:
        if (cond.faultActive)    return ADCSMode::SAFE_MODE;
        if (cond.estimatorConverged &&
            cond.attitudeErrorDeg < ModeConditions::COARSE_THRESHOLD_DEG)
            return ADCSMode::FINE_POINTING;
        return ADCSMode::COARSE_POINTING;

    case ADCSMode::FINE_POINTING:
        if (cond.attitudeErrorDeg > 2.0 * ModeConditions::COARSE_THRESHOLD_DEG)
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

}  // namespace cubesat
