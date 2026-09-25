#pragma once

#include "Core/FlightLoop.h"
#include <array>

namespace cubesat {

// High-level ADCS manager — wraps FlightLoop and exposes a simpler interface
// for the mission-layer code (scenario runners, command handlers).
class ADCSManager {
public:
    explicit ADCSManager(const FlightLoop::Config& cfg = {});

    // Advance one control cycle.
    bool step();

    // Accessors
    [[nodiscard]] const FlightLoop&     loop()     const noexcept { return loop_; }
    [[nodiscard]] const SatelliteState& state()    const noexcept;
    [[nodiscard]] ADCSMode              mode()     const noexcept;
    [[nodiscard]] uint64_t              ticks()    const noexcept;
    [[nodiscard]] uint64_t              overruns() const noexcept { return loop_.overruns(); }
    [[nodiscard]] bool                  faultActive() const noexcept { return loop_.faultActive(); }
    [[nodiscard]] const FaultManager&   faults()   const noexcept { return loop_.faults(); }
    [[nodiscard]] const EKFState&       ekfState() const noexcept { return loop_.ekfState(); }
    [[nodiscard]] std::array<double,3>  wheelSpeeds() const noexcept {
        return {loop_.wheelSpeed(0), loop_.wheelSpeed(1), loop_.wheelSpeed(2)};
    }

    // Commands
    void setTargetAttitude(const Quaternion<BodyFrame, InertialFrame>& q);
    void commandMode(ADCSMode m) noexcept { loop_.commandMode(m); }
    bool setActuatorEnabled(int idx, bool enabled) noexcept { return loop_.setActuatorEnabled(idx, enabled); }
    void injectSensorFault(SensorId sensor, bool failed);
    void injectWheelFault(int axis, bool failed);
    void injectMagnetorquerFault(bool failed) { loop_.injectMagnetorquerFault(failed); }
    void resetFaults() noexcept { loop_.clearFaults(); }

private:
    FlightLoop loop_;
    uint64_t   ticks_{0};
};

}  // namespace cubesat
