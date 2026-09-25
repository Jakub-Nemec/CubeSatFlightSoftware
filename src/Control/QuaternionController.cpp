#include "QuaternionController.h"
#include <cmath>

namespace cubesat {

Vector3<BodyFrame> QuaternionController::compute(
    const SatelliteState& current,
    const SatelliteState& target,
    double /*dt*/)
{
    const auto& q_c = current.attitude;
    const auto& q_t = target.attitude;

    // Error quaternion (raw Hamilton product of q_t^* and q_c)
    const double ew = q_t.w()*q_c.w() + q_t.x()*q_c.x() + q_t.y()*q_c.y() + q_t.z()*q_c.z();
    const double ex = q_t.w()*q_c.x() - q_t.x()*q_c.w() - q_t.y()*q_c.z() + q_t.z()*q_c.y();
    const double ey = q_t.w()*q_c.y() + q_t.x()*q_c.z() - q_t.y()*q_c.w() - q_t.z()*q_c.x();
    const double ez = q_t.w()*q_c.z() - q_t.x()*q_c.y() + q_t.y()*q_c.x() - q_t.z()*q_c.w();

    // Shortest-path sign correction
    const double sign = (ew < 0.0) ? -1.0 : 1.0;
    const Vector3<BodyFrame> q_err_v{ex*sign, ey*sign, ez*sign};

    // PD law: τ = −Kp·q_err − Kd·ω
    Vector3<BodyFrame> tau_raw =
        q_err_v * (-p_.Kp) - current.angularVelocity * p_.Kd;

    // Rate-command form with slew-rate limit (see header)
    if (p_.maxRate > 0.0 && p_.Kd > 0.0) {
        Vector3<BodyFrame> omega_cmd = q_err_v * (-p_.Kp / p_.Kd);
        const double n = omega_cmd.norm();
        if (n > p_.maxRate) omega_cmd = omega_cmd * (p_.maxRate / n);
        tau_raw = (omega_cmd - current.angularVelocity) * p_.Kd;
    }

    // Output clamp
    const double mag = tau_raw.norm();
    if (mag > p_.maxTorque && mag > 1e-15)
        return tau_raw * (p_.maxTorque / mag);
    return tau_raw;
}

}  // namespace cubesat
