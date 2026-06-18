#pragma once

#include "Interfaces/IActuator.h"

namespace cubesat {

// Magnetorquer (magnetic torque rod) model.
//
// Produces torque: τ = m × B
// where m is the magnetic dipole moment [A·m²] and B is the field in body frame [T].
//
// The command is the desired dipole moment vector in body frame.
class Magnetorquer final : public IActuator {
public:
    struct Params {
        double maxDipole{0.2};  // maximum dipole moment magnitude [A·m²]
    };

    Magnetorquer() : p_({}) {}
    explicit Magnetorquer(Params p) : p_(p) {}

    // Command dipole moment m [A·m²] in body frame; B is external field in body frame.
    // Returns torque τ = m × B in body frame [N·m].
    Vector3<BodyFrame> applyTorque(const Vector3<BodyFrame>& command) override;

    // Set the current external magnetic field (body frame) before calling applyTorque.
    void setMagneticField(const Vector3<BodyFrame>& B_body) noexcept { B_ = B_body; }

    void step(double /*dt*/) override {}
    void reset() override { dipole_ = {}; failed_ = false; }
    void injectFault(bool failed) override { failed_ = failed; }

    [[nodiscard]] bool isOperational() const override { return !failed_; }
    [[nodiscard]] bool isSaturated()   const override {
        return dipole_.norm() >= p_.maxDipole;
    }
    [[nodiscard]] Vector3<BodyFrame> dipole() const noexcept { return dipole_; }

private:
    Params             p_;
    Vector3<BodyFrame> B_{};       // current magnetic field in body frame
    Vector3<BodyFrame> dipole_{};  // last commanded dipole
    bool               failed_{false};
};

}  // namespace cubesat
