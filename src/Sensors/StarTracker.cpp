#include "StarTracker.h"
#include <cmath>

namespace cubesat {

StarTracker::StarTracker(Params p, uint64_t seed) : p_(p), rng_(seed) {}

void StarTracker::update(const SatelliteState& state, double /*dt*/) {
    meas_.timestamp = state.time;
    if (failed_) {
        meas_.valid = false;
        return;
    }

    // Add small noise to true attitude via perturbation quaternion
    // Noise modelled as rotation by tiny angle around random axis
    const double angle = rng_.gaussian(0.0, p_.noiseStddev);
    const double ax = rng_.gaussian(0.0, 1.0);
    const double ay = rng_.gaussian(0.0, 1.0);
    const double az = rng_.gaussian(0.0, 1.0);
    const double norm = std::sqrt(ax*ax + ay*ay + az*az);
    const double s = std::sin(angle * 0.5) / (norm > 1e-10 ? norm : 1.0);

    Quaternion<BodyFrame, BodyFrame> dq{
        std::cos(angle * 0.5), ax*s, ay*s, az*s};

    // Apply noise: q_meas = q_true * dq (small perturbation)
    // For star tracker we approximate noise in the final quaternion elements
    const auto& q = state.attitude;
    meas_.attitude = Quaternion<BodyFrame, InertialFrame>{
        q.w() + dq.w()*1e-4,
        q.x() + dq.x()*1e-4,
        q.y() + dq.y()*1e-4,
        q.z() + dq.z()*1e-4
    }.normalized();

    meas_.valid = true;
}

}  // namespace cubesat
