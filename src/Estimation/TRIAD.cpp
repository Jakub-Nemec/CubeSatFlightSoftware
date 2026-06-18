#include "TRIAD.h"

namespace cubesat {

Quaternion<BodyFrame, InertialFrame> TRIAD::compute(
    const Vector3<BodyFrame>&    r1_body,
    const Vector3<InertialFrame>& r1_ref,
    const Vector3<BodyFrame>&    r2_body,
    const Vector3<InertialFrame>& r2_ref) noexcept
{
    // Normalise primary reference vectors
    const Vector3<BodyFrame>     b1 = r1_body.normalized();
    const Vector3<InertialFrame> r1 = r1_ref.normalized();

    // Build TRIAD body triad
    const Vector3<BodyFrame> b2_raw = b1.cross(r2_body.normalized());
    const double b2n = b2_raw.norm();
    if (b2n < 1e-10) return Quaternion<BodyFrame, InertialFrame>::identity();
    const Vector3<BodyFrame> b2 = b2_raw * (1.0 / b2n);
    const Vector3<BodyFrame> b3 = b1.cross(b2);

    // Build TRIAD reference triad
    const Vector3<InertialFrame> r2_raw = r1.cross(r2_ref.normalized());
    const double r2n = r2_raw.norm();
    if (r2n < 1e-10) return Quaternion<BodyFrame, InertialFrame>::identity();
    const Vector3<InertialFrame> r2 = r2_raw * (1.0 / r2n);
    const Vector3<InertialFrame> r3 = r1.cross(r2);

    // A_BI = [r1|r2|r3] * [b1|b2|b3]^T  — body-to-inertial rotation matrix
    // A_BI(i,j) = sum_k r_k_i * b_k_j
    const Matrix3 A_BI{
        r1.x()*b1.x() + r2.x()*b2.x() + r3.x()*b3.x(),
        r1.x()*b1.y() + r2.x()*b2.y() + r3.x()*b3.y(),
        r1.x()*b1.z() + r2.x()*b2.z() + r3.x()*b3.z(),
        r1.y()*b1.x() + r2.y()*b2.x() + r3.y()*b3.x(),
        r1.y()*b1.y() + r2.y()*b2.y() + r3.y()*b3.y(),
        r1.y()*b1.z() + r2.y()*b2.z() + r3.y()*b3.z(),
        r1.z()*b1.x() + r2.z()*b2.x() + r3.z()*b3.x(),
        r1.z()*b1.y() + r2.z()*b2.y() + r3.z()*b3.y(),
        r1.z()*b1.z() + r2.z()*b2.z() + r3.z()*b3.z()
    };

    // fromRotationMatrix expects A_BI (body-to-inertial)
    return Quaternion<BodyFrame, InertialFrame>::fromRotationMatrix(A_BI);
}

}  // namespace cubesat
