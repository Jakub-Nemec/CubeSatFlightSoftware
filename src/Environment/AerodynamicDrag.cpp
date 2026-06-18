#include "AerodynamicDrag.h"
#include <cmath>

namespace cubesat {

Vector3<BodyFrame> AerodynamicDrag::torque(
    const Vector3<InertialFrame>& velocity_eci,
    const Quaternion<BodyFrame, InertialFrame>& q_body_to_inertial) const noexcept
{
    const double v2 = velocity_eci.normSquared();
    if (v2 < 1e-6) return {};

    const double v = std::sqrt(v2);
    // Drag force in ECI frame: F = -½·ρ·Cd·A·v² · v̂
    const Vector3<InertialFrame> v_hat = velocity_eci * (1.0 / v);
    const double dragMag = 0.5 * p_.atmoRho * p_.dragCoeff * p_.area_m2 * v2;
    const Vector3<InertialFrame> F_eci = v_hat * (-dragMag);

    // Rotate force to body frame
    const Quaternion<InertialFrame, BodyFrame> q_I2B = q_body_to_inertial.conjugate();
    const Vector3<BodyFrame> F_body = q_I2B.rotate(F_eci);

    // Torque = r_cp × F
    return p_.copOffset.cross(F_body);
}

}  // namespace cubesat
