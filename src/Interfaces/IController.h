#pragma once

#include "DataModels/SatelliteState.h"
#include "Math/Vector3.h"
#include "Common/Types.h"

namespace cubesat {

// Abstract interface for attitude controllers.
class IController {
public:
    virtual ~IController() = default;

    // Compute the desired torque in body frame given current estimated state,
    // target attitude, and time step.  Returns commanded torque [N·m].
    virtual Vector3<BodyFrame> compute(
        const SatelliteState& estimate,
        const SatelliteState& target,
        double dt) = 0;

    virtual void reset() = 0;
};

}  // namespace cubesat
