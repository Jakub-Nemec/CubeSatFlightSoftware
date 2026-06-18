#pragma once

#include "Common/Random.h"
#include "DataModels/SatelliteState.h"
#include "DataModels/SensorMeasurements.h"

namespace cubesat {

class SunSensor {
public:
    struct Params {
        double noiseStddev{5e-3};  // [rad] angular noise sigma
    };

    SunSensor(Params p, uint64_t seed = 3);

    // trueBodySunDir: unit vector toward Sun in body frame (computed from orbit + attitude).
    void update(const SatelliteState& state,
                const Vector3<BodyFrame>& trueSunDirBody,
                bool sunVisible,
                double dt);

    [[nodiscard]] SunSensorMeasurement getMeasurement() const { return meas_; }
    [[nodiscard]] bool isValid() const { return !failed_ && meas_.sunVisible; }
    void injectFault(bool f) { failed_ = f; }

private:
    Params               p_;
    Random               rng_;
    SunSensorMeasurement meas_;
    bool                 failed_{false};
};

}  // namespace cubesat
