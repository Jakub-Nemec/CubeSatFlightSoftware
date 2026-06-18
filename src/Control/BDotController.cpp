#include "BDotController.h"
#include <cmath>

namespace cubesat {

Vector3<BodyFrame> BDotController::compute(const Vector3<BodyFrame>& B_body, double dt) {
    if (firstCall_) {
        prevB_ = B_body;
        firstCall_ = false;
        return {};
    }

    // Ḃ ≈ (B_now - B_prev) / dt
    const Vector3<BodyFrame> Bdot = (B_body - prevB_) * (1.0 / dt);
    prevB_ = B_body;

    // m = −k · Ḃ
    Vector3<BodyFrame> m = Bdot * (-p_.gain);

    // Clamp to max dipole
    const double mn = m.norm();
    if (mn > p_.maxDipole && mn > 1e-15)
        m = m * (p_.maxDipole / mn);

    return m;
}

}  // namespace cubesat
