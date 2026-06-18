#pragma once

#include "Math/Matrix3.h"
#include "Math/Vector3.h"
#include "Common/Types.h"

namespace cubesat {

// Inertia tensor of the spacecraft body, expressed in the body frame.
// Invariants enforced at construction time:
//   - Symmetric (I_ij == I_ji)
//   - Positive definite (all principal moments > 0)
class InertiaTensor {
public:
    // Diagonal tensor (principal axes aligned with body frame)
    static InertiaTensor diagonal(double Ixx, double Iyy, double Izz);

    // Full symmetric tensor — off-diagonal products of inertia included.
    static InertiaTensor full(double Ixx, double Iyy, double Izz,
                               double Ixy, double Ixz, double Iyz);

    // Apply I·omega:  angular-momentum contribution
    [[nodiscard]] Vector3<BodyFrame> multiply(const Vector3<BodyFrame>& omega) const;

    // Compute angular acceleration: alpha = I⁻¹ · (tau - omega × (I·omega))
    [[nodiscard]] Vector3<BodyFrame> angularAcceleration(
        const Vector3<BodyFrame>& omega,
        const Vector3<BodyFrame>& torque) const;

    [[nodiscard]] const Matrix3& matrix()        const noexcept { return I_; }
    [[nodiscard]] const Matrix3& inverseMatrix() const noexcept { return Iinv_; }

    // Physical invariants
    [[nodiscard]] bool isSymmetric(double tol = 1e-10)       const noexcept;
    [[nodiscard]] bool isPositiveDefinite()                   const noexcept;

private:
    explicit InertiaTensor(const Matrix3& I);

    Matrix3 I_;
    Matrix3 Iinv_;
};

}  // namespace cubesat
