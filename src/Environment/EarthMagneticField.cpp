#include "EarthMagneticField.h"
#include <cmath>

namespace cubesat {

Vector3<InertialFrame> EarthMagneticField::fieldECI(
    const Vector3<InertialFrame>& r_eci) noexcept
{
    // Dipole moment magnitude [T·m³]
    constexpr double M = constants::EARTH_DIPOLE_MOMENT;

    const double r = r_eci.norm();
    if (r < 1.0) return {};   // degenerate guard

    const double r3 = r * r * r;

    // Dipole direction: +Z axis (Earth's magnetic North approximation)
    // m_hat = (0, 0, 1)
    // B = M/r³ * (3*(m_hat·r_hat)*r_hat - m_hat)
    const Vector3<InertialFrame> r_hat = r_eci.normalized();
    const double dot_mhat_rhat = r_hat.z();  // m_hat · r_hat = r_hat.z

    return (r_hat * (3.0 * dot_mhat_rhat) - Vector3<InertialFrame>{0, 0, 1}) * (M / r3);
}

Vector3<BodyFrame> EarthMagneticField::fieldBody(
    const Vector3<InertialFrame>& r_eci,
    const Quaternion<BodyFrame, InertialFrame>& q_body_to_inertial) noexcept
{
    const Vector3<InertialFrame> B_eci = fieldECI(r_eci);
    // q_body_to_inertial: rotates body -> inertial
    // We want body frame: rotate inertial -> body using conjugate
    const Quaternion<InertialFrame, BodyFrame> q_inertial_to_body = q_body_to_inertial.conjugate();
    return q_inertial_to_body.rotate(B_eci);
}

}  // namespace cubesat
