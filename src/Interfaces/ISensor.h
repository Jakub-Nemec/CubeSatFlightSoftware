#pragma once

#include "DataModels/SatelliteState.h"
#include "DataModels/SensorMeasurements.h"

namespace cubesat {

// Abstract interface for all sensor models.
// Concrete implementations (Gyroscope, Magnetometer, …) inject noise
// and faults through the same interface so the estimator layer is testable
// without real physics.
class ISensor {
public:
    virtual ~ISensor() = default;

    // Update the sensor model given the true spacecraft state and time step.
    virtual void update(const SatelliteState& state, double dt) = 0;

    // Retrieve the latest measurement.  Call after update().
    virtual SensorPacket getMeasurement() const = 0;

    // Inject a failure (for fault-injection tests).
    virtual void injectFault(bool failed) { (void)failed; }

    [[nodiscard]] virtual bool isValid() const = 0;
};

}  // namespace cubesat
