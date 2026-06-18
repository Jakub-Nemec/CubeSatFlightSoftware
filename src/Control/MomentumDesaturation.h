#pragma once

#include "Math/Vector3.h"
#include "Common/Types.h"

namespace cubesat {

// Cross-product momentum desaturation (Bdot-type unloading).
//
// Computes a magnetic dipole command that creates a torque opposing the
// accumulated reaction-wheel angular momentum:
//
//   m = K · (H_wheels × B) / |B|²
//
// The resulting torque τ = m × B ≈ −K · H_w⊥  (component of H perpendicular
// to B) disturbs the satellite body.  The attitude controller compensates by
// commanding the wheels to decelerate, gradually draining stored momentum.
//
// Constraint: only the component of H_w perpendicular to B is controllable
// at any instant.  On average (over one orbit), roughly 2/3 of the total
// wheel momentum can be dumped.  Desaturation is therefore completed over
// fractions of an orbital period, not within a single step.
class MomentumDesaturation {
public:
    struct Params {
        double gain{1e6};       // large value ensures output always clamps to maxDipole
        double maxDipole{5.0};  // [A·m²] saturation limit
    };

    MomentumDesaturation() : p_({}) {}
    explicit MomentumDesaturation(Params p) : p_(p) {}

    // Returns the desired magnetic dipole [A·m²] to dump H_wheels.
    // H_wheels: total wheel angular momentum vector in body frame [N·m·s].
    // B_body:   magnetic field in body frame [T].
    [[nodiscard]] Vector3<BodyFrame>
    compute(const Vector3<BodyFrame>& H_wheels,
            const Vector3<BodyFrame>& B_body) const noexcept;

private:
    Params p_;
};

}  // namespace cubesat
