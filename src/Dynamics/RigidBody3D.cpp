#include "RigidBody3D.h"
#include <cmath>

namespace cubesat {

RigidBody3D::RigidBody3D(const InertiaTensor& I) : I_(I) {}

RigidBody3D::AttState RigidBody3D::deriv(
    const AttState& x,
    const Vector3<BodyFrame>& tau,
    const Vector3<BodyFrame>& h_w) const noexcept
{
    const Vector3<BodyFrame> omega{x.ox, x.oy, x.oz};

    // Euler equation: omega_dot = I^-1 * (tau - omega x (I*omega + h_w))
    const Vector3<BodyFrame> omegaDot = I_.angularAcceleration(omega, tau - omega.cross(h_w));

    // Quaternion kinematics: q_dot = 0.5 * q * omega_pure
    // Using Quaternion's derivative() helper
    const Quaternion<BodyFrame, InertialFrame> q{x.qw, x.qx, x.qy, x.qz};
    const Quaternion<BodyFrame, InertialFrame> qdot = q.derivative(x.ox, x.oy, x.oz);

    return {qdot.w(), qdot.x(), qdot.y(), qdot.z(),
            omegaDot.x(), omegaDot.y(), omegaDot.z()};
}

void RigidBody3D::step(SatelliteState& state,
                        const Vector3<BodyFrame>& externalTorque,
                        double dt,
                        const Vector3<BodyFrame>& wheelMomentum)
{
    const auto& att = state.attitude;
    const auto& omega = state.angularVelocity;

    AttState s0{att.w(), att.x(), att.y(), att.z(),
                omega.x(), omega.y(), omega.z()};

    // RK4 — captures torque and wheel momentum by reference; no heap allocation.
    // h_w is held constant over the step (wheels are integrated separately).
    const AttState s1 = rk4_step<AttState>(s0, state.time, dt,
        [this, &externalTorque, &wheelMomentum](const AttState& x, double /*t*/) {
            return deriv(x, externalTorque, wheelMomentum);
        });

    // Renormalize quaternion to prevent drift
    const double qnorm = std::sqrt(s1.qw*s1.qw + s1.qx*s1.qx +
                                   s1.qy*s1.qy + s1.qz*s1.qz);

    state.attitude = Quaternion<BodyFrame, InertialFrame>{
        s1.qw/qnorm, s1.qx/qnorm, s1.qy/qnorm, s1.qz/qnorm};
    state.angularVelocity = Vector3<BodyFrame>{s1.ox, s1.oy, s1.oz};
    state.time += dt;
}

Vector3<BodyFrame> RigidBody3D::angularMomentum(const SatelliteState& state) const {
    return I_.multiply(state.angularVelocity);
}

double RigidBody3D::kineticEnergy(const SatelliteState& state) const {
    const Vector3<BodyFrame> Iomega = I_.multiply(state.angularVelocity);
    return 0.5 * state.angularVelocity.dot(Iomega);
}

}  // namespace cubesat
