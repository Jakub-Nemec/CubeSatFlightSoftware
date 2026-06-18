#include "Magnetometer.h"

namespace cubesat {

Magnetometer::Magnetometer(Params p, uint64_t seed) : p_(p), rng_(seed) {}

void Magnetometer::update(const SatelliteState& state,
                           const Vector3<BodyFrame>& trueFieldBody,
                           double /*dt*/)
{
    meas_.timestamp = state.time;
    if (failed_) {
        meas_.valid = false;
        meas_.field = {};
        return;
    }

    meas_.field = trueFieldBody + Vector3<BodyFrame>{
        rng_.gaussian(0.0, p_.noiseStddev),
        rng_.gaussian(0.0, p_.noiseStddev),
        rng_.gaussian(0.0, p_.noiseStddev)
    };
    meas_.valid = true;
}

}  // namespace cubesat
