#pragma once

#include "DataModels/SatelliteState.h"
#include "DataModels/SensorMeasurements.h"
#include "Math/Quaternion.h"
#include "Math/Vector3.h"

namespace cubesat {

// Abstract interface for attitude estimators (TRIAD, EKF, …).
class IEstimator {
public:
    virtual ~IEstimator() = default;

    // Feed sensor measurements and propagate the estimate by dt [s].
    virtual void update(const SensorPacket& measurements, double dt) = 0;

    // Retrieve the current attitude estimate.
    [[nodiscard]] virtual Quaternion<BodyFrame, InertialFrame> getAttitude() const = 0;

    // Retrieve the estimated angular velocity (gyro with bias removed) [rad/s].
    [[nodiscard]] virtual Vector3<BodyFrame> getAngularVelocity() const = 0;

    // True if the estimator has converged and its output can be trusted.
    [[nodiscard]] virtual bool isConverged() const = 0;
};

}  // namespace cubesat
