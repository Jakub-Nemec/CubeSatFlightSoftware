#pragma once

#include "Math/Vector3.h"
#include "Common/Types.h"

namespace cubesat {

// Abstract interface for all actuator models.
class IActuator {
public:
    virtual ~IActuator() = default;

    // Apply the commanded output and return the actual torque produced [N·m] in body frame.
    virtual Vector3<BodyFrame> applyTorque(const Vector3<BodyFrame>& command) = 0;

    // Step the actuator internal model by dt [s].
    virtual void step(double dt) = 0;

    // Reset actuator to zero state.
    virtual void reset() = 0;

    // Inject a failure (for fault-injection tests).
    virtual void injectFault(bool failed) { (void)failed; }

    [[nodiscard]] virtual bool isOperational() const = 0;
    [[nodiscard]] virtual bool isSaturated()   const = 0;
};

}  // namespace cubesat
