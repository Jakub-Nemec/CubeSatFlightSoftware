#pragma once

#include "Math/Vector3.h"
#include "Math/Quaternion.h"
#include "Common/Types.h"
#include "Common/Constants.h"

namespace cubesat {

// Earth's magnetic field model — tilted dipole approximation.
//
// The magnetic dipole is aligned with the Earth's rotation axis for simplicity
// (untilted dipole).  B field in ECI frame at position r [m]:
//
//   B = (μ₀/4π·m/r³) · (3(m̂·r̂)r̂ − m̂)
//
// where m̂ = [0, 0, 1] (dipole along +Z), r̂ = r/|r|.
//
// To get B in body frame, rotate using spacecraft attitude.
class EarthMagneticField {
public:
    // B field at ECI position r, returned in ECI frame [T]
    [[nodiscard]] static Vector3<InertialFrame>
    fieldECI(const Vector3<InertialFrame>& r_eci) noexcept;

    // B field in body frame, given ECI position and attitude
    [[nodiscard]] static Vector3<BodyFrame>
    fieldBody(const Vector3<InertialFrame>& r_eci,
              const Quaternion<BodyFrame, InertialFrame>& q_body_to_inertial) noexcept;
};

}  // namespace cubesat
