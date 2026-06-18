#include "MomentumDesaturation.h"

namespace cubesat {

Vector3<BodyFrame> MomentumDesaturation::compute(
    const Vector3<BodyFrame>& H_wheels,
    const Vector3<BodyFrame>& B_body) const noexcept
{
    const double bSq = B_body.dot(B_body);
    if (bSq < 1e-20) return {};

    // m = K · (H_w × B) / |B|²
    // Positive K: creates torque τ = m × B opposing H_w, which causes the
    // attitude controller to decelerate the wheels as it compensates.
    const Vector3<BodyFrame> mRaw = H_wheels.cross(B_body) * (p_.gain / bSq);

    const double mn = mRaw.norm();
    if (mn > p_.maxDipole && mn > 1e-15)
        return mRaw * (p_.maxDipole / mn);
    return mRaw;
}

}  // namespace cubesat
