#include "StateVector.h"

namespace cubesat {

EKFState::EKFState()
    : attitude(Quaternion<BodyFrame, InertialFrame>::identity()),
      gyroBias{}
{
    // Initialise covariance: 6×6 diagonal
    // [0..2]: attitude error variance (rad²)
    // [3..5]: bias error variance (rad²/s²)
    constexpr double attVar  = 0.1 * 0.1;
    constexpr double biasVar = 1e-4 * 1e-4;
    for (int i = 0; i < 6; ++i)
        P[static_cast<std::size_t>(i * 6 + i)] = (i < 3) ? attVar : biasVar;
}

}  // namespace cubesat
