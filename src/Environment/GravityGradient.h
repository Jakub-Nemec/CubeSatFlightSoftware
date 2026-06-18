#pragma once

#include "Math/Vector3.h"
#include "Math/Quaternion.h"
#include "Dynamics/InertiaTensor.h"
#include "Common/Types.h"
#include "Common/Constants.h"

namespace cubesat {

// Gravity gradient torque.
//
// τ_gg = (3μ/r³) · r̂_body × (I · r̂_body)
//
// where r̂_body is the nadir unit vector expressed in body frame.
// This is valid for near-circular orbits.
class GravityGradient {
public:
    [[nodiscard]] static Vector3<BodyFrame> torque(
        const Vector3<InertialFrame>& r_eci,
        const Quaternion<BodyFrame, InertialFrame>& q_body_to_inertial,
        const InertiaTensor& I) noexcept;
};

}  // namespace cubesat
