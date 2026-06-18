#pragma once

#include "Core/FlightLoop.h"
#include <array>

namespace cubesat {

// High-level ADCS manager — wraps FlightLoop and exposes a simpler interface
// for the mission-layer code (scenario runners, command handlers).
class ADCSManager {
public:
    explicit ADCSManager(FlightLoop::Config cfg = {});

    // Advance one control cycle.
    bool step();

    // Accessors
    [[nodiscard]] const SatelliteState& state()    const noexcept;
    [[nodiscard]] ADCSMode              mode()     const noexcept;
    [[nodiscard]] uint64_t              ticks()    const noexcept;
    [[nodiscard]] const EKFState&       ekfState() const noexcept { return loop_.ekfState(); }
    [[nodiscard]] std::array<double,3>  wheelSpeeds() const noexcept {
        return {loop_.wheelSpeed(0), loop_.wheelSpeed(1), loop_.wheelSpeed(2)};
    }

    // Commands
    void setTargetAttitude(const Quaternion<BodyFrame, InertialFrame>& q);
    void injectSensorFault(const char* sensor, bool failed);
    void injectWheelFault(int axis, bool failed);

private:
    FlightLoop loop_;
    uint64_t   ticks_{0};
};

}  // namespace cubesat
