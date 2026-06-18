#include "ReactionWheel.h"
#include <cmath>
#include <algorithm>

namespace cubesat {

ReactionWheel::ReactionWheel(Params p) : p_(p) {}

Vector3<BodyFrame> ReactionWheel::applyTorque(const Vector3<BodyFrame>& command) {
    if (failed_) return {};

    // Project command onto spin axis
    double cmdScalar = command.dot(p_.spinAxis);

    // Clamp to max torque
    cmdScalar = std::clamp(cmdScalar, -p_.maxTorque, p_.maxTorque);

    // Check saturation: if wheel is at max speed and command would accelerate further
    saturated_ = false;
    if (std::abs(speed_) >= p_.maxSpeed) {
        // Only allow torque that decelerates the wheel
        if ((speed_ > 0.0 && cmdScalar > 0.0) ||
            (speed_ < 0.0 && cmdScalar < 0.0)) {
            cmdScalar = 0.0;
            saturated_ = true;
        }
    }

    torqueActual_ = cmdScalar;
    // Return torque on spacecraft (reaction): opposite of wheel acceleration
    return p_.spinAxis * (-torqueActual_);
}

void ReactionWheel::step(double dt) {
    if (failed_) return;
    // Wheel angular acceleration: alpha = torque / I_wheel
    const double alpha = torqueActual_ / p_.momentOfInertia;
    speed_ += alpha * dt;
    speed_ = std::clamp(speed_, -p_.maxSpeed, p_.maxSpeed);
}

void ReactionWheel::reset() {
    speed_ = 0.0;
    torqueActual_ = 0.0;
    saturated_ = false;
    failed_ = false;
}

}  // namespace cubesat
