#pragma once

#include "Math/Vector3.h"
#include "Common/Types.h"

namespace cubesat {

// B-Dot detumbling controller.
//
// Computes magnetorquer dipole command proportional to the time-derivative
// of the measured magnetic field in body frame:
//
//   m = −k · Ḃ_body
//
// This passively damps angular velocity because Ḃ ≈ −ω × B for slow body rotation.
// Output is the magnetic dipole command [A·m²] — must be cross-multiplied with B
// by the Magnetorquer to get torque.
class BDotController {
public:
    struct Params {
        double gain{5e3};       // [A·m²·s/T]
        double maxDipole{0.2};  // [A·m²]
    };

    BDotController() : p_({}) {}
    explicit BDotController(Params p) : p_(p) {}

    // Compute dipole command.
    // B_body: current magnetometer measurement [T].
    // dt: time step [s].
    Vector3<BodyFrame> compute(const Vector3<BodyFrame>& B_body, double dt);

    void reset() { prevB_ = {}; firstCall_ = true; }

private:
    Params p_;
    Vector3<BodyFrame> prevB_{};
    bool               firstCall_{true};
};

}  // namespace cubesat
