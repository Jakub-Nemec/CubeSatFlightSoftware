#pragma once

#include "Interfaces/IController.h"
#include "PIDController.h"

namespace cubesat {

// Quaternion-error attitude controller.
//
// Computes attitude error as:
//   q_error = q_target^* ⊗ q_current   (error quaternion in target frame)
// Then uses the vector part of q_error as the angular error signal.
// Shortest-path correction: if q_error.w < 0, negate q_error.
//
// PD control on angular error, with damping from angular velocity feedback.
//
// With maxRate > 0 the law is written in rate-command form
//   ω_cmd = sat(−(Kp/Kd)·q_err, maxRate),   τ = Kd·(ω_cmd − ω)
// which is identical to τ = −Kp·q_err − Kd·ω while |ω_cmd| < maxRate, but caps
// the slew rate for large errors instead of spinning the spacecraft up.
class QuaternionController final : public IController {
public:
    struct Params {
        double Kp{5.0};     // proportional gain [N·m / rad]
        double Kd{1.0};     // derivative gain [N·m·s / rad]
        double maxTorque{0.05};  // output clamp [N·m]
        double maxRate{0.0};     // slew-rate limit [rad/s]; 0 = unlimited (plain PD)
    };

    QuaternionController() : p_({}) {}
    explicit QuaternionController(Params p) : p_(p) {}

    Vector3<BodyFrame> compute(
        const SatelliteState& current,
        const SatelliteState& target,
        double dt) override;

    void reset() override {}

private:
    Params p_;
};

}  // namespace cubesat
