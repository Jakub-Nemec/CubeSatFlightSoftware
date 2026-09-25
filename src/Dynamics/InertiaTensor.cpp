#include "InertiaTensor.h"
#include <cmath>
#include <stdexcept>

namespace cubesat {

InertiaTensor InertiaTensor::diagonal(double Ixx, double Iyy, double Izz) {
    Matrix3 I{};
    I(0,0) = Ixx; I(1,1) = Iyy; I(2,2) = Izz;
    return InertiaTensor{I};
}

InertiaTensor InertiaTensor::full(double Ixx, double Iyy, double Izz,
                                   double Ixy, double Ixz, double Iyz) {
    Matrix3 I{};
    I(0,0) =  Ixx; I(0,1) = -Ixy; I(0,2) = -Ixz;
    I(1,0) = -Ixy; I(1,1) =  Iyy; I(1,2) = -Iyz;
    I(2,0) = -Ixz; I(2,1) = -Iyz; I(2,2) =  Izz;
    return InertiaTensor{I};
}

InertiaTensor::InertiaTensor(const Matrix3& I) : I_(I), Iinv_(I.inverse()) {
    // Enforce the documented invariants.  Construction happens once at
    // start-up, never in the hot path, so throwing here is acceptable.
    if (!isSymmetric() || !isPositiveDefinite())
        throw std::invalid_argument("InertiaTensor must be symmetric positive definite");
}

Vector3<BodyFrame> InertiaTensor::multiply(const Vector3<BodyFrame>& omega) const {
    return I_ * omega;
}

Vector3<BodyFrame> InertiaTensor::angularAcceleration(
    const Vector3<BodyFrame>& omega,
    const Vector3<BodyFrame>& torque) const
{
    // Euler's equation: I·ω̇ = τ − ω × (I·ω)
    const Vector3<BodyFrame> Iomega   = I_ * omega;
    const Vector3<BodyFrame> gyroscopic = omega.cross(Iomega);
    const Vector3<BodyFrame> net      = torque - gyroscopic;
    return Iinv_ * net;
}

bool InertiaTensor::isSymmetric(double tol) const noexcept {
    return std::abs(I_(0,1) - I_(1,0)) < tol &&
           std::abs(I_(0,2) - I_(2,0)) < tol &&
           std::abs(I_(1,2) - I_(2,1)) < tol;
}

bool InertiaTensor::isPositiveDefinite() const noexcept {
    // Sylvester criterion: all leading principal minors > 0
    const double m1 = I_(0,0);
    const double m2 = I_(0,0)*I_(1,1) - I_(0,1)*I_(1,0);
    const double m3 = I_.determinant();
    return m1 > 0.0 && m2 > 0.0 && m3 > 0.0;
}

}  // namespace cubesat
