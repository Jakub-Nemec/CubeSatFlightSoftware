#include "ADCSManager.h"
#include <cstring>

namespace cubesat {

ADCSManager::ADCSManager(FlightLoop::Config cfg) : loop_(cfg) {}

bool ADCSManager::step() {
    ++ticks_;
    return loop_.step();
}

const SatelliteState& ADCSManager::state() const noexcept { return loop_.state(); }
ADCSMode              ADCSManager::mode()  const noexcept { return loop_.mode(); }
uint64_t              ADCSManager::ticks() const noexcept { return ticks_; }

void ADCSManager::setTargetAttitude(const Quaternion<BodyFrame, InertialFrame>& q) {
    loop_.setTargetAttitude(q);
}

void ADCSManager::injectSensorFault(const char* sensor, bool failed) {
    if (std::strcmp(sensor, "gyro") == 0)
        loop_.injectGyroFault(failed);
    else if (std::strcmp(sensor, "mag") == 0)
        loop_.injectMagFault(failed);
}

void ADCSManager::injectWheelFault(int axis, bool failed) {
    loop_.injectRWFault(axis, failed);
}

}  // namespace cubesat
