#include "StarTracker.h"
#include <cmath>

namespace cubesat {

StarTracker::StarTracker(Params p, uint64_t seed) : p_(p), rng_(seed) {
    // Produce a solution on the very first eligible tick.
    sinceLast_ = (p_.updateRateHz > 0.0) ? 1.0 / p_.updateRateHz : 0.0;
}

void StarTracker::update(const SatelliteState& state, double dt) {
    meas_.timestamp = state.time;
    meas_.fresh     = false;
    if (failed_) {
        meas_.valid = false;
        return;
    }
    meas_.valid = true;

    sinceLast_ += dt;
    const double period = (p_.updateRateHz > 0.0) ? 1.0 / p_.updateRateHz : 0.0;
    if (sinceLast_ + 1e-9 < period) return;           // between solutions
    if (state.angularVelocity.norm() > p_.maxRate) return;  // lost lock
    sinceLast_ = 0.0;

    // Small-angle error rotation δq ≈ [1, δθ/2], then renormalise.
    const double hx = 0.5 * rng_.gaussian(0.0, p_.noiseStddev);
    const double hy = 0.5 * rng_.gaussian(0.0, p_.noiseStddev);
    const double hz = 0.5 * rng_.gaussian(0.0, p_.noiseStddev);
    const double n  = std::sqrt(1.0 + hx*hx + hy*hy + hz*hz);
    const double dw = 1.0 / n, dx = hx / n, dy = hy / n, dz = hz / n;

    // q_meas = q_true ⊗ δq  (Hamilton product; error expressed in the body
    // frame, matching the EKF's right-multiplicative error convention).
    // Written out explicitly because the frame-typed operator* composes
    // Quaternion<A,B>·Quaternion<B,C> and a body-frame δq does not fit that.
    const auto& q = state.attitude;
    meas_.attitude = Quaternion<BodyFrame, InertialFrame>{
        q.w()*dw - q.x()*dx - q.y()*dy - q.z()*dz,
        q.w()*dx + q.x()*dw + q.y()*dz - q.z()*dy,
        q.w()*dy - q.x()*dz + q.y()*dw + q.z()*dx,
        q.w()*dz + q.x()*dy - q.y()*dx + q.z()*dw
    }.normalized();
    meas_.fresh = true;
}

}  // namespace cubesat
