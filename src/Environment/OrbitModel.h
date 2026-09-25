#pragma once

#include "Math/Vector3.h"
#include "Common/Types.h"
#include "Common/Constants.h"

namespace cubesat {

// Two-body Keplerian orbit propagator (circular-orbit simplification available).
//
// Propagates position and velocity under Earth's gravity only (no perturbations).
// Position in ECI frame; velocity in ECI frame.
class OrbitModel {
public:
    // Initialise a circular orbit at altitude [m] and inclination [rad].
    // The satellite starts on the +X axis (ascending node) moving prograde.
    static OrbitModel circular(double altitude_m, double inclination_rad = 0.0);

    // Initialise from ECI state directly.
    OrbitModel(Vector3<InertialFrame> r0, Vector3<InertialFrame> v0);

    // Propagate orbit state by dt [s] using simple Kepler two-body dynamics.
    void step(double dt);

    [[nodiscard]] Vector3<InertialFrame> position() const noexcept { return r_; }
    [[nodiscard]] Vector3<InertialFrame> velocity() const noexcept { return v_; }

    // Unit vector toward the Sun in ECI.  The Sun moves along the ecliptic
    // (obliquity 23.44°) once per year, starting at the vernal equinox (+X) at
    // t = 0.  Parallax between Earth centre and spacecraft is negligible.
    [[nodiscard]] Vector3<InertialFrame> sunDirectionECI() const noexcept;

    // True when the spacecraft is inside Earth's shadow (cylindrical model):
    // behind the Earth w.r.t. the Sun and within one Earth radius of the
    // Earth–Sun line.
    [[nodiscard]] bool inEclipse() const noexcept;

    // Orbital radius [m]
    [[nodiscard]] double radius() const noexcept { return r_.norm(); }

    // Orbital period [s] for current state
    [[nodiscard]] double period() const noexcept;

    [[nodiscard]] double time() const noexcept { return t_; }

private:
    Vector3<InertialFrame> r_;  // ECI position [m]
    Vector3<InertialFrame> v_;  // ECI velocity [m/s]
    double t_{0.0};             // elapsed time [s]
};

}  // namespace cubesat
