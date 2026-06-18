#pragma once

#include "Math/Vector3.h"
#include "Math/Quaternion.h"
#include "Common/Types.h"

namespace cubesat {

// Aerodynamic drag torque model for LEO.
//
// τ_aero ≈ F_drag × r_cp
// where F_drag = -½ρCdA·v²·v̂  and r_cp is CoP-to-CoM offset [m].
class AerodynamicDrag {
public:
    struct Params {
        double dragCoeff{2.2};          // Cd (dimensionless)
        double area_m2{0.01};           // cross-sectional area [m²]
        double atmoRho{3e-12};          // atmospheric density [kg/m³] at 400 km
        Vector3<BodyFrame> copOffset;   // centre-of-pressure offset from CoM [m]
    };

    AerodynamicDrag() : p_({}) {}
    explicit AerodynamicDrag(Params p) : p_(p) {}

    // Compute aerodynamic torque in body frame [N·m].
    [[nodiscard]] Vector3<BodyFrame> torque(
        const Vector3<InertialFrame>& velocity_eci,
        const Quaternion<BodyFrame, InertialFrame>& q_body_to_inertial) const noexcept;

private:
    Params p_;
};

}  // namespace cubesat
