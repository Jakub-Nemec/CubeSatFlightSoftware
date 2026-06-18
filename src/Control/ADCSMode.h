#pragma once

#include <cstdint>

namespace cubesat {

// ADCS operational modes (state machine).
// Transitions:
//   DETUMBLING → SAFE_MODE → COARSE_POINTING → FINE_POINTING
// Any mode → SAFE_MODE on fault.
enum class ADCSMode : uint8_t {
    DETUMBLING      = 0,  // B-dot detumbling — first mode after separation
    SAFE_MODE       = 1,  // Attitude maintained with minimum resources
    COARSE_POINTING = 2,  // Coarse attitude control (PID on quaternion error)
    FINE_POINTING   = 3,  // High-accuracy pointing (EKF + quaternion controller)
};

// Mode transition conditions (evaluated by ADCSManager each cycle)
struct ModeConditions {
    double angularVelocityNorm{0.0};   // [rad/s] current |ω|
    double attitudeErrorDeg{0.0};      // [deg] pointing error
    bool   estimatorConverged{false};
    bool   faultActive{false};

    // Threshold constants
    // 0.22 rad/s: practical ceiling achievable by B-dot against a dipole Earth B-field
    // model at 400 km (orbital field variation creates a ~0.20 rad/s equilibrium floor).
    // Reaction wheels complete the fine de-spin in COARSE/FINE_POINTING modes.
    static constexpr double DETUMBLE_THRESHOLD   = 0.22;  // [rad/s] exit detumbling
    static constexpr double COARSE_THRESHOLD_DEG = 5.0;   // [deg]   enter fine pointing
};

// Determine next mode given current mode and conditions.
[[nodiscard]] ADCSMode transitionMode(ADCSMode current,
                                       const ModeConditions& cond) noexcept;

const char* adcsModeToString(ADCSMode m) noexcept;

}  // namespace cubesat
