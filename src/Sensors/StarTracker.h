#pragma once

#include "Common/Random.h"
#include "DataModels/SatelliteState.h"
#include "DataModels/SensorMeasurements.h"

namespace cubesat {

// Star tracker: provides high-accuracy attitude measurement.
//
// Produces a new attitude solution at updateRateHz, but only while the body
// rate is below maxRate (star images smear at higher rates and the tracker
// loses lock).  Noise is a small random rotation applied in the body frame:
//   q_meas = q_true ⊗ δq(δθ),   δθ ~ N(0, σ²·I₃)
class StarTracker {
public:
    struct Params {
        double noiseStddev{1e-4};   // [rad] per-axis attitude error sigma (≈ 20″)
        double updateRateHz{5.0};   // [Hz] solution rate
        double maxRate{0.035};      // [rad/s] max body rate for a valid solution (≈ 2°/s)
    };

    StarTracker(Params p, uint64_t seed = 4);

    void update(const SatelliteState& state, double dt);

    [[nodiscard]] StarTrackerMeasurement getMeasurement() const { return meas_; }
    [[nodiscard]] bool isValid() const { return !failed_; }
    [[nodiscard]] const Params& params() const noexcept { return p_; }
    void injectFault(bool f) { failed_ = f; }

private:
    Params                  p_;
    Random                  rng_;
    StarTrackerMeasurement  meas_;
    double                  sinceLast_{0.0};  // time since the last solution [s]
    bool                    failed_{false};
};

}  // namespace cubesat
