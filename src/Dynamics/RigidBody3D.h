#pragma once

#include "InertiaTensor.h"
#include "DataModels/SatelliteState.h"
#include "Math/RK4.h"

namespace cubesat {

// Rigid-body attitude dynamics integrator.
//
// Integrates:
//   ω̇ = I⁻¹ · (τ − ω × (I·ω))    (Euler's rotational equations)
//   q̇ = ½ · q ⊗ ω_pure             (quaternion kinematics)
//
// Uses RK4 for both equations simultaneously.
// Zero heap allocation in step() — state is a plain struct on the stack.
class RigidBody3D {
public:
    explicit RigidBody3D(const InertiaTensor& I);

    // Advance the attitude state by dt [s] under external torque [N·m] in body frame.
    void step(SatelliteState& state, const Vector3<BodyFrame>& externalTorque, double dt);

    // Angular momentum vector in body frame: L = I·ω
    [[nodiscard]] Vector3<BodyFrame> angularMomentum(const SatelliteState& state) const;

    // Rotational kinetic energy: T = ½ ω·(I·ω)
    [[nodiscard]] double kineticEnergy(const SatelliteState& state) const;

    [[nodiscard]] const InertiaTensor& inertia() const noexcept { return I_; }

private:
    InertiaTensor I_;

    // RK4 state struct (stack-only, no heap)
    struct AttState {
        double qw, qx, qy, qz;  // quaternion (body-to-inertial)
        double ox, oy, oz;       // angular velocity in body frame [rad/s]

        AttState operator+(const AttState& rhs) const noexcept {
            return {qw+rhs.qw, qx+rhs.qx, qy+rhs.qy, qz+rhs.qz,
                    ox+rhs.ox, oy+rhs.oy, oz+rhs.oz};
        }
        AttState operator*(double s) const noexcept {
            return {qw*s, qx*s, qy*s, qz*s, ox*s, oy*s, oz*s};
        }
        friend AttState operator*(double s, const AttState& a) noexcept { return a * s; }
    };

    AttState deriv(const AttState& x, const Vector3<BodyFrame>& tau) const noexcept;
};

}  // namespace cubesat
