#include "PIDController.h"
#include <algorithm>

namespace cubesat {

double PIDController::compute(double error, double dt) {
    integral_ += error * dt;
    integral_ = std::clamp(integral_, -g_.maxIntegral, g_.maxIntegral);

    const double derivative = (dt > 1e-15) ? (error - prevError_) / dt : 0.0;
    prevError_ = error;

    const double output = g_.Kp * error + g_.Ki * integral_ + g_.Kd * derivative;
    return std::clamp(output, -g_.maxOutput, g_.maxOutput);
}

Vector3<BodyFrame> PIDController3::compute(const Vector3<BodyFrame>& error, double dt) {
    return {
        x_.compute(error.x(), dt),
        y_.compute(error.y(), dt),
        z_.compute(error.z(), dt)
    };
}

}  // namespace cubesat
