#pragma once

#include "Math/Vector3.h"
#include "Math/Quaternion.h"
#include "Common/Types.h"
#include <array>

namespace cubesat {

// EKF attitude-determination state vector.
// State: [q_w, q_x, q_y, q_z, b_x, b_y, b_z]  (quaternion + gyro bias)
// Covariance: 6×6 (error-state: 3 for attitude error, 3 for bias)
struct EKFState {
    Quaternion<BodyFrame, InertialFrame> attitude;   // body-to-inertial
    Vector3<BodyFrame>                   gyroBias;    // estimated gyro bias [rad/s]

    // 6×6 covariance matrix (row-major): [phi_err (3) | bias_err (3)]
    std::array<double, 36> P{};

    EKFState();
};

}  // namespace cubesat
