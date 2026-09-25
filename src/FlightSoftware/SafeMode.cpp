#include "SafeMode.h"

namespace cubesat {

bool SafeMode::shouldActivate(const FaultManager& faults) noexcept {
    // Wheel saturation is handled by momentum desaturation and a star-tracker
    // outage only degrades accuracy (the EKF continues on magnetometer + Sun),
    // so neither warrants dropping to safe mode; every other fault does.
    for (const FaultType t : {FaultType::GYRO_FAILURE, FaultType::MAG_FAILURE,
                              FaultType::SUN_FAILURE,  FaultType::WHEEL_FAILURE,
                              FaultType::WATCHDOG})
        if (faults.hasFault(t)) return true;
    return false;
}

}  // namespace cubesat
