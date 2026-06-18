#pragma once

#include "Common/Random.h"
#include "DataModels/SatelliteState.h"
#include "DataModels/SensorMeasurements.h"

namespace cubesat {

// Gyroscope sensor model with Gaussian noise and random-walk bias drift.
// All noise is deterministic given the RNG seed.
class Gyroscope {
public:
    struct Params {
        double noiseStddev{1e-4};    // [rad/s] measurement noise sigma
        double biasStddev{1e-5};     // [rad/s/sqrt(s)] bias random-walk sigma
        double initialBias{0.0};     // initial bias [rad/s] (same on all axes here)
    };

    Gyroscope(Params p, uint64_t seed = 1);

    void update(const SatelliteState& state, double dt);
    [[nodiscard]] GyroMeasurement getMeasurement() const { return meas_; }
    [[nodiscard]] Vector3<BodyFrame> getBias() const { return bias_; }
    [[nodiscard]] bool isValid() const { return !failed_; }
    void injectFault(bool f) { failed_ = f; }

private:
    Params             p_;
    Random             rng_;
    GyroMeasurement    meas_;
    Vector3<BodyFrame> bias_;
    bool               failed_{false};
};

}  // namespace cubesat
