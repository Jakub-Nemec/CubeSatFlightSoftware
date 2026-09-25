#pragma once

#include "Math/Vector3.h"
#include "Math/Quaternion.h"
#include "Common/Types.h"
#include "Common/Constants.h"

namespace cubesat {

// Tilted-dipole parameters (namespace scope so they can be default arguments).
struct MagneticFieldParams {
    double poleLatitudeRad{80.65 * constants::DEG2RAD};   // geomagnetic N pole latitude
    double poleLongitudeRad{-72.68 * constants::DEG2RAD}; // geomagnetic N pole longitude (ECEF)
    double greenwichAngleAtEpochRad{0.0};                  // θ₀: ECEF–ECI angle at t = 0
    bool   earthRotation{true};                            // rotate the dipole with the Earth
};

// Earth's magnetic field model — tilted, Earth-fixed dipole.
//
// B field in ECI frame at position r [m] and time t [s]:
//
//   B = (M/r³) · (3(m̂·r̂)r̂ − m̂)
//
// m̂ is the dipole moment direction.  Earth's dipole points toward the
// geomagnetic *south* pole, i.e. m̂ = −n̂ where n̂ is the geomagnetic north pole
// direction (IGRF-13 epoch 2020: 80.65° N, 72.68° W, tilt ≈ 9.4°).  The pole is
// fixed in ECEF and rotates with the Earth, so in ECI:
//
//   n̂_ECI(t) = Rz(ω_E·t + θ₀) · n̂_ECEF
//
// With this model a satellite in an inclined orbit sees a field that changes
// direction along the orbit, which is what makes B-dot detumbling and magnetic
// momentum unloading work.  (An untilted dipole in an equatorial orbit gives a
// constant field and leaves one axis permanently uncontrollable.)
class EarthMagneticField {
public:
    using Params = MagneticFieldParams;

    // Untilted dipole aligned with the rotation axis (useful for analytic tests).
    [[nodiscard]] static Params axialDipole() noexcept {
        Params p;
        p.poleLatitudeRad = constants::PI / 2.0;
        p.poleLongitudeRad = 0.0;
        return p;
    }

    // Geomagnetic north pole direction in ECI at time t.
    [[nodiscard]] static Vector3<InertialFrame>
    northPoleECI(double t, const Params& p = Params{}) noexcept;

    // B field at ECI position r and time t, returned in ECI frame [T]
    [[nodiscard]] static Vector3<InertialFrame>
    fieldECI(const Vector3<InertialFrame>& r_eci, double t = 0.0,
             const Params& p = Params{}) noexcept;

    // B field in body frame, given ECI position, attitude and time
    [[nodiscard]] static Vector3<BodyFrame>
    fieldBody(const Vector3<InertialFrame>& r_eci,
              const Quaternion<BodyFrame, InertialFrame>& q_body_to_inertial,
              double t = 0.0, const Params& p = Params{}) noexcept;
};

}  // namespace cubesat
