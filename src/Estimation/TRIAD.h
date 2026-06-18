#pragma once

#include "Interfaces/IEstimator.h"
#include "Math/Vector3.h"
#include "Math/Matrix3.h"
#include "Math/Quaternion.h"
#include "Common/Types.h"

namespace cubesat {

// TRIAD (Three-Axis Attitude Determination) algorithm.
//
// Given two reference vectors in inertial frame (r1_I, r2_I) and their
// measurements in body frame (r1_B, r2_B), compute the attitude quaternion
// q such that r_B = q^* * r_I * q (or via the rotation matrix).
//
// Convention: returns Quaternion<BodyFrame, InertialFrame> (body-to-inertial).
class TRIAD {
public:
    // Compute attitude from two vector pairs.
    // r1 is the primary reference (higher weight), r2 is secondary.
    // Returns Quaternion<BodyFrame, InertialFrame>.
    [[nodiscard]] static Quaternion<BodyFrame, InertialFrame> compute(
        const Vector3<BodyFrame>&    r1_body,
        const Vector3<InertialFrame>& r1_ref,
        const Vector3<BodyFrame>&    r2_body,
        const Vector3<InertialFrame>& r2_ref) noexcept;
};

}  // namespace cubesat
