#pragma once

#include "DataModels/SatelliteState.h"
#include "Dynamics/InertiaTensor.h"
#include "Dynamics/RigidBody3D.h"
#include "Environment/OrbitModel.h"
#include "Environment/EarthMagneticField.h"
#include "Environment/GravityGradient.h"
#include "Environment/AerodynamicDrag.h"
#include "Sensors/Gyroscope.h"
#include "Sensors/Magnetometer.h"
#include "Sensors/SunSensor.h"
#include "Sensors/StarTracker.h"
#include "Actuators/ReactionWheel.h"
#include "Actuators/Magnetorquer.h"
#include "Estimation/EKF.h"
#include "Control/ADCSMode.h"
#include "Control/BDotController.h"
#include "Control/QuaternionController.h"
#include "Control/MomentumDesaturation.h"
#include "Core/Scheduler.h"

namespace cubesat {

// Main flight control loop — runs at a fixed 100 Hz simulation rate.
//
// Execution order each step():
//   1. Environment update (orbit propagation, B-field, Sun direction)
//   2. Sensor update (gyro, magnetometer, sun sensor, star tracker)
//   3. State estimation (EKF predict + correct)
//   4. Mode transition check
//   5. Control computation
//   6. Actuator command
//   7. Dynamics integration (RK4)
//
// Zero-allocation hot path: no dynamic memory in step().
class FlightLoop {
public:
    struct Config {
        double dt{0.01};           // step size [s]
        double loopRateHz{100.0};  // nominal rate [Hz]
        bool   enableGravGrad{true};
        bool   enableAeroDrag{true};
    };

    FlightLoop();
    explicit FlightLoop(Config cfg);

    // Single deterministic step.  Returns false if overrun detected.
    bool step();

    // Run for n steps.
    void run(int nSteps);

    // State accessors
    [[nodiscard]] const SatelliteState& state()   const noexcept { return state_; }
    [[nodiscard]] const EKFState&       ekfState() const noexcept { return ekf_.state(); }
    [[nodiscard]] ADCSMode              mode()     const noexcept { return mode_; }
    [[nodiscard]] uint64_t              overruns() const noexcept { return scheduler_.overrunCount(); }
    [[nodiscard]] double wheelSpeed(std::size_t i) const noexcept { return rw_[i].speed(); }

    // Inject fault into a sensor or actuator
    void injectGyroFault(bool failed)   { gyro_.injectFault(failed); }
    void injectMagFault(bool failed)    { magnetometer_.injectFault(failed); }
    void injectRWFault(int idx, bool f) { if(idx<3) rw_[static_cast<std::size_t>(idx)].injectFault(f); }

    // Set target attitude
    void setTargetAttitude(const Quaternion<BodyFrame, InertialFrame>& q) {
        target_.attitude = q;
    }

private:
    Config        cfg_;
    SatelliteState state_;
    SatelliteState target_;  // desired attitude

    InertiaTensor I_;
    RigidBody3D   dynamics_;
    OrbitModel    orbit_;

    Gyroscope     gyro_;
    Magnetometer  magnetometer_;
    SunSensor     sunSensor_;
    StarTracker   starTracker_;

    ReactionWheel rw_[3];    // X, Y, Z axis wheels
    Magnetorquer  mtq_;      // single 3-axis magnetorquer model

    EKF  ekf_;
    BDotController       bdot_;
    QuaternionController qctrl_;
    MomentumDesaturation mdesat_;  // momentum unloading via magnetorquer

    Scheduler     scheduler_;
    ADCSMode      mode_{ADCSMode::DETUMBLING};
};

}  // namespace cubesat
