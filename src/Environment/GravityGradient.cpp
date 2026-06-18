#include "GravityGradient.h"
#include <cmath>

namespace cubesat {

Vector3<BodyFrame> GravityGradient::torque(
    const Vector3<InertialFrame>& r_eci,
    const Quaternion<BodyFrame, InertialFrame>& q_body_to_inertial,
    const InertiaTensor& I) noexcept
{
    const double r = r_eci.norm();
    if (r < 1.0) return {};

    const double coef = 3.0 * constants::MU_EARTH / (r * r * r);

    // Nadir unit vector in inertial frame: points from satellite toward Earth
    const Vector3<InertialFrame> nadir_eci = (-r_eci).normalized();

    // Rotate nadir to body frame
    const Quaternion<InertialFrame, BodyFrame> q_I2B = q_body_to_inertial.conjugate();
    const Vector3<BodyFrame> nadir_body = q_I2B.rotate(nadir_eci);

    // τ_gg = (3μ/r³) · nadir × (I · nadir)
    const Vector3<BodyFrame> I_nadir = I.multiply(nadir_body);
    return (nadir_body.cross(I_nadir)) * coef;
}

}  // namespace cubesat
