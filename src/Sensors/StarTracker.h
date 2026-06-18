#pragma once

#include "Common/Random.h"
#include "DataModels/SatelliteState.h"
#include "DataModels/SensorMeasurements.h"

namespace cubesat {

// Star tracker: provides high-accuracy attitude measurement.
class StarTracker {
public:
    struct Params {
        double noiseStddev{1e-4};  // [rad] pointing error sigma
    };

    StarTracker(Params p, uint64_t seed = 4);

    void update(const SatelliteState& state, double dt);

    [[nodiscard]] StarTrackerMeasurement getMeasurement() const { return meas_; }
    [[nodiscard]] bool isValid() const { return !failed_; }
    void injectFault(bool f) { failed_ = f; }

private:
    Params                  p_;
    Random                  rng_;
    StarTrackerMeasurement  meas_;
    bool                    failed_{false};
};

}  // namespace cubesat
