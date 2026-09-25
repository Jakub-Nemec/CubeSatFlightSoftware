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
    COARSE_POINTING = 2,  // Slew to target on reaction wheels
    FINE_POINTING   = 3,  // High-accuracy pointing (EKF + quaternion controller)
};

inline constexpr int ADCS_MODE_COUNT = 4;

// Mode transition thresholds.  Every forward transition has a matching
// backward transition with a wider threshold (hysteresis), and a mode must be
// held for at least minDwellS before a forward transition, so noise around a
// threshold cannot make the state machine chatter.
struct ModeThresholds {
    double detumbleExitRate{0.02};    // [rad/s] |ω| below which detumbling is complete
    double detumbleEntryRate{0.05};   // [rad/s] |ω| above which detumbling is re-entered
    double fineEntryDeg{2.0};         // [deg]   pointing error to enter FINE_POINTING
    double fineExitDeg{5.0};          // [deg]   pointing error to fall back to COARSE
    double fineEntryRate{0.005};      // [rad/s] |ω| must also be this low to enter FINE
    double minDwellS{10.0};           // [s]     minimum time in a mode before moving forward
};

// Inputs to the mode state machine, evaluated each cycle from *estimated* state.
struct ModeConditions {
    double angularVelocityNorm{0.0};   // [rad/s] estimated |ω|
    double attitudeErrorDeg{0.0};      // [deg] estimated pointing error
    double timeInModeS{0.0};           // [s] time spent in the current mode
    bool   estimatorConverged{false};
    bool   faultActive{false};
};

// Determine next mode given current mode and conditions.
[[nodiscard]] ADCSMode transitionMode(ADCSMode current,
                                       const ModeConditions& cond,
                                       const ModeThresholds& thr = ModeThresholds{}) noexcept;

[[nodiscard]] const char* adcsModeToString(ADCSMode m) noexcept;

// Parse a mode name ("DETUMBLING", "SAFE_MODE", …).  Returns false if unknown.
[[nodiscard]] bool adcsModeFromString(const char* name, ADCSMode& out) noexcept;

}  // namespace cubesat
