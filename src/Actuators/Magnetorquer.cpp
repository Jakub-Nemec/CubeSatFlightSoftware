#include "Magnetorquer.h"
#include <cmath>

namespace cubesat {

Vector3<BodyFrame> Magnetorquer::applyTorque(const Vector3<BodyFrame>& command) {
    if (failed_) return {};

    // Clamp dipole moment to maximum magnitude
    const double cmdNorm = command.norm();
    if (cmdNorm > p_.maxDipole && cmdNorm > 0.0) {
        dipole_ = command * (p_.maxDipole / cmdNorm);
    } else {
        dipole_ = command;
    }

    // τ = m × B
    return dipole_.cross(B_);
}

}  // namespace cubesat
