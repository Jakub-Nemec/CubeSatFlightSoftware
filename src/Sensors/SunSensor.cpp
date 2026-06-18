#include "SunSensor.h"
#include <cmath>

namespace cubesat {

SunSensor::SunSensor(Params p, uint64_t seed) : p_(p), rng_(seed) {}

void SunSensor::update(const SatelliteState& state,
                        const Vector3<BodyFrame>& trueSunDirBody,
                        bool sunVisible,
                        double /*dt*/)
{
    meas_.timestamp  = state.time;
    meas_.sunVisible = sunVisible;
    if (failed_ || !sunVisible) {
        meas_.valid = !failed_;
        meas_.sunDirection = {};
        return;
    }

    // Add small angular noise by perturbing the unit vector
    Vector3<BodyFrame> noisy = trueSunDirBody + Vector3<BodyFrame>{
        rng_.gaussian(0.0, p_.noiseStddev),
        rng_.gaussian(0.0, p_.noiseStddev),
        rng_.gaussian(0.0, p_.noiseStddev)
    };
    const double n = noisy.norm();
    meas_.sunDirection = (n > 1e-10) ? noisy * (1.0/n) : trueSunDirBody;
    meas_.valid = true;
}

}  // namespace cubesat
