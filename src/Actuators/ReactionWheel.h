#pragma once

#include "Interfaces/IActuator.h"

namespace cubesat {

// Single-axis reaction wheel model.
//
// The wheel spins along its spin axis (spinAxis in body frame).
// Command is the desired torque on the spacecraft [N·m] along the spin axis.
// By Newton's 3rd law the wheel exerts −τ on the spacecraft and +τ on itself.
//
// Invariant: the total angular momentum of (spacecraft + wheel) is conserved when
// no external torque acts.
class ReactionWheel final : public IActuator {
public:
    struct Params {
        Vector3<BodyFrame> spinAxis;   // unit vector (spin axis in body frame)
        double momentOfInertia{0.02};  // wheel MoI [kg·m²]
        double maxSpeed{500.0};        // saturation speed [rad/s]
        double maxTorque{0.01};        // maximum torque magnitude [N·m]
    };

    explicit ReactionWheel(Params p);

    Vector3<BodyFrame> applyTorque(const Vector3<BodyFrame>& command) override;
    void step(double dt) override;
    void reset() override;
    void injectFault(bool failed) override { failed_ = failed; }

    [[nodiscard]] bool isOperational() const override { return !failed_; }
    [[nodiscard]] bool isSaturated()   const override { return saturated_; }
    [[nodiscard]] double speed()       const noexcept { return speed_; }
    [[nodiscard]] double angularMomentum() const noexcept {
        return p_.momentOfInertia * speed_;
    }
    // Angular momentum vector in body frame [N·m·s].
    [[nodiscard]] Vector3<BodyFrame> momentumVector() const noexcept {
        return p_.spinAxis * (p_.momentOfInertia * speed_);
    }

private:
    Params p_;
    double speed_{0.0};       // current wheel speed [rad/s]
    double torqueActual_{0.0};
    bool   saturated_{false};
    bool   failed_{false};
};

}  // namespace cubesat
