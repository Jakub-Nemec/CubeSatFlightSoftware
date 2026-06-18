#include "Gyroscope.h"
#include <cmath>

namespace cubesat {

Gyroscope::Gyroscope(Params p, uint64_t seed)
    : p_(p), rng_(seed),
      bias_{p.initialBias, p.initialBias, p.initialBias}
{}

void Gyroscope::update(const SatelliteState& state, double dt) {
    meas_.timestamp = state.time;
    if (failed_) {
        meas_.valid = false;
        meas_.angularVelocity = {};
        return;
    }

    // Bias random walk: bias += N(0, biasStddev * sqrt(dt))
    const double biasDrift = p_.biasStddev * std::sqrt(dt);
    bias_ = bias_ + Vector3<BodyFrame>{
        rng_.gaussian(0.0, biasDrift),
        rng_.gaussian(0.0, biasDrift),
        rng_.gaussian(0.0, biasDrift)
    };

    // Measurement = true + bias + noise
    const auto& omega = state.angularVelocity;
    meas_.angularVelocity = omega + bias_ + Vector3<BodyFrame>{
        rng_.gaussian(0.0, p_.noiseStddev),
        rng_.gaussian(0.0, p_.noiseStddev),
        rng_.gaussian(0.0, p_.noiseStddev)
    };
    meas_.valid = true;
}

}  // namespace cubesat
