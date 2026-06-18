#pragma once

#include "Math/Vector3.h"
#include "Math/Quaternion.h"
#include "Common/Types.h"
#include <cstdint>
#include <array>

namespace cubesat {

// Telemetry packet sent to ground (or logged to CSV).
// Fixed-size to avoid heap allocation.
struct TelemetryData {
    double   timestamp{0.0};      // [s] mission elapsed time

    // Orbital
    std::array<double, 3> position{};    // ECI [m]
    std::array<double, 3> velocity{};    // ECI [m/s]

    // Attitude
    std::array<double, 4> attitude{};    // quaternion [w,x,y,z] body-to-inertial
    std::array<double, 3> angularVelocity{};  // body frame [rad/s]

    // Estimated attitude (from EKF)
    std::array<double, 4> attitudeEst{};
    std::array<double, 3> gyroBiasEst{};

    // Actuator states
    std::array<double, 3> reactionWheelSpeed{};    // [rad/s]
    std::array<double, 3> reactionWheelTorque{};   // [N·m]
    std::array<double, 3> magnetorquerDipole{};     // [A·m²]

    // Environmental
    std::array<double, 3> magneticFieldBody{};  // [T]
    std::array<double, 3> sunDirectionBody{};   // unit vector

    // Mode and health
    uint8_t adcsMode{0};
    bool    faultActive{false};
    uint8_t activeFaults{0};
};

}  // namespace cubesat
