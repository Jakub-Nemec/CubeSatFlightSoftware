#include "EarthMagneticField.h"
#include <cmath>

namespace cubesat {

Vector3<InertialFrame> EarthMagneticField::northPoleECI(double t, const Params& p) noexcept {
    const double cl = std::cos(p.poleLatitudeRad);
    const double theta = p.greenwichAngleAtEpochRad +
                         (p.earthRotation ? constants::OMEGA_EARTH * t : 0.0);
    const double lon = p.poleLongitudeRad + theta;  // ECEF longitude rotated into ECI
    return {cl * std::cos(lon), cl * std::sin(lon), std::sin(p.poleLatitudeRad)};
}

Vector3<InertialFrame> EarthMagneticField::fieldECI(
    const Vector3<InertialFrame>& r_eci, double t, const Params& p) noexcept
{
    // Dipole moment magnitude [T·m³]
    constexpr double M = constants::EARTH_DIPOLE_MOMENT;

    const double r = r_eci.norm();
    if (r < 1.0) return {};   // degenerate guard

    const double r3 = r * r * r;

    // Dipole moment points toward the geomagnetic south pole.
    const Vector3<InertialFrame> m_hat = -northPoleECI(t, p);
    const Vector3<InertialFrame> r_hat = r_eci * (1.0 / r);

    return (r_hat * (3.0 * m_hat.dot(r_hat)) - m_hat) * (M / r3);
}

Vector3<BodyFrame> EarthMagneticField::fieldBody(
    const Vector3<InertialFrame>& r_eci,
    const Quaternion<BodyFrame, InertialFrame>& q_body_to_inertial,
    double t, const Params& p) noexcept
{
    const Vector3<InertialFrame> B_eci = fieldECI(r_eci, t, p);
    // q_body_to_inertial: rotates body -> inertial
    // We want body frame: rotate inertial -> body using conjugate
    const Quaternion<InertialFrame, BodyFrame> q_inertial_to_body = q_body_to_inertial.conjugate();
    return q_inertial_to_body.rotate(B_eci);
}

}  // namespace cubesat
