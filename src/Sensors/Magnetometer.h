#pragma once

#include "Common/Random.h"
#include "DataModels/SatelliteState.h"
#include "DataModels/SensorMeasurements.h"

namespace cubesat {

// Magnetometer sensor model.
class Magnetometer {
public:
    struct Params {
        double noiseStddev{1e-8};  // [T] measurement noise sigma
    };

    Magnetometer(Params p, uint64_t seed = 2);

    // Update given true state and Earth's magnetic field in body frame [T].
    void update(const SatelliteState& state,
                const Vector3<BodyFrame>& trueFieldBody,
                double dt);

    [[nodiscard]] MagnetometerMeasurement getMeasurement() const { return meas_; }
    [[nodiscard]] bool isValid() const { return !failed_; }
    void injectFault(bool f) { failed_ = f; }

private:
    Params                     p_;
    Random                     rng_;
    MagnetometerMeasurement    meas_;
    bool                       failed_{false};
};

}  // namespace cubesat
