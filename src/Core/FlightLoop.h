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
#include "FlightSoftware/FaultManager.h"
#include "FlightSoftware/Watchdog.h"
#include "Common/Constants.h"

namespace cubesat {

enum class SensorId : uint8_t { GYRO, MAGNETOMETER, SUN_SENSOR, STAR_TRACKER };

// Main flight control loop — runs at a fixed 100 Hz simulation rate.
//
// Execution order each step():
//   1. Environment update (orbit propagation, B-field, Sun direction, eclipse)
//   2. Sensor update (gyro, magnetometer, sun sensor, star tracker)
//   3. State estimation (EKF predict + correct)
//   4. Fault detection + mode transition check (on estimated state only)
//   5. Control computation (from measurements / estimate only)
//   6. Actuator command + environmental disturbances
//   7. Dynamics integration (RK4)
//   8. Deadline check (wall-clock execution time vs. budget → watchdog)
//
// Zero-allocation hot path: no dynamic memory in step().
class FlightLoop {
public:
    // Complete simulation configuration.  Defaults describe a 3U CubeSat in a
    // 400 km, 51.6° orbit with realistic actuator sizes.
    struct Config {
        // --- Timing ---
        double dt{0.01};           // step size [s]
        double loopRateHz{100.0};  // nominal rate [Hz]; budget per step = 1/rate
        bool   checkTiming{true};  // measure step execution time for overrun detection
        Watchdog::Config watchdog{};

        // --- Orbit & environment ---
        double altitude{400e3};                          // [m]
        double inclination{51.6 * constants::DEG2RAD};   // [rad]
        bool   enableGravGrad{true};
        bool   enableAeroDrag{true};
        bool   enableEclipse{true};
        EarthMagneticField::Params magField{};
        AerodynamicDrag::Params aero{2.2, 0.03, 3e-12, Vector3<BodyFrame>{0.005, 0.002, 0.01}};

        // --- Spacecraft ---
        double Ixx{0.05}, Iyy{0.06}, Izz{0.08};          // principal inertia [kg·m²]
        Vector3<BodyFrame> initialAngularVelocity{0.10, -0.06, 0.05};  // [rad/s] tip-off
        Quaternion<BodyFrame, InertialFrame> initialAttitude{};
        Quaternion<BodyFrame, InertialFrame> targetAttitude{};
        ADCSMode initialMode{ADCSMode::DETUMBLING};

        // --- Sensors (seeds are derived from rngSeed) ---
        uint64_t rngSeed{1};
        Gyroscope::Params    gyro{};
        Magnetometer::Params magnetometer{};
        SunSensor::Params    sunSensor{};
        StarTracker::Params  starTracker{};
        bool useStarTracker{true};

        // --- Actuators ---
        double rwInertia{2.0e-5};     // wheel rotor inertia [kg·m²]
        double rwMaxSpeed{600.0};     // [rad/s] (≈ 5700 rpm) → h_max ≈ 12 mN·m·s
        double rwMaxTorque{2.0e-3};   // [N·m]
        double mtqMaxDipole{0.2};     // [A·m²]

        // --- Estimation & control ---
        EKF::Params ekf{};
        double bdotGain{2.0e5};              // [A·m²·s/T]
        double safeModeBdotScale{1.0};       // B-dot scale in SAFE_MODE
        double pointingKp{3.0e-3};           // [N·m / rad]  (ωn ≈ 0.2 rad/s)
        double pointingKd{2.5e-2};           // [N·m·s / rad] (ζ ≈ 1)
        double maxSlewRate{0.02};            // [rad/s] slew-rate limit (≈ 1.1°/s)
        double desatGain{5.0e-3};            // [1/s] momentum dumping rate
        ModeThresholds modes{};
    };

    FlightLoop();
    explicit FlightLoop(const Config& cfg);

    // Single deterministic step.  Returns false if the step overran its budget.
    bool step();

    // Run for n steps.
    void run(int nSteps);

    // State accessors
    [[nodiscard]] const Config&         config()   const noexcept { return cfg_; }
    [[nodiscard]] const SatelliteState& state()    const noexcept { return state_; }
    [[nodiscard]] const EKFState&       ekfState() const noexcept { return ekf_.state(); }
    [[nodiscard]] const EKF&            ekf()      const noexcept { return ekf_; }
    [[nodiscard]] ADCSMode              mode()     const noexcept { return mode_; }
    [[nodiscard]] double                timeInMode() const noexcept { return timeInMode_; }
    [[nodiscard]] double                time()     const noexcept { return state_.time; }
    [[nodiscard]] uint64_t              overruns() const noexcept { return scheduler_.overrunCount(); }
    [[nodiscard]] const Scheduler&      scheduler() const noexcept { return scheduler_; }
    [[nodiscard]] double wheelSpeed(std::size_t i) const noexcept { return i < 3 ? rw_[i].speed() : 0.0; }
    [[nodiscard]] Vector3<BodyFrame>    wheelMomentum() const noexcept;
    [[nodiscard]] bool                  inEclipse() const noexcept { return eclipse_; }
    [[nodiscard]] const FaultManager&   faults()   const noexcept { return faults_; }
    [[nodiscard]] bool                  faultActive() const noexcept;

    // True pointing error (truth vs. target) [deg] — for evaluation only;
    // the flight software itself never sees this.
    [[nodiscard]] double truePointingErrorDeg() const noexcept;
    // Estimation error (truth vs. EKF) [deg] — for evaluation only.
    [[nodiscard]] double estimationErrorDeg() const noexcept;

    // Clear all latched faults (ground command RESET_FAULT).
    // Faults whose cause persists are re-detected on the next step().
    void clearFaults() noexcept { faults_.reset(); watchdog_.reset(); }

    // Inject fault into a sensor or actuator
    void injectSensorFault(SensorId s, bool failed);
    void injectGyroFault(bool failed)   { injectSensorFault(SensorId::GYRO, failed); }
    void injectMagFault(bool failed)    { injectSensorFault(SensorId::MAGNETOMETER, failed); }
    void injectRWFault(int idx, bool f) {
        if (idx >= 0 && idx < 3) rw_[static_cast<std::size_t>(idx)].injectFault(f);
    }
    void injectMagnetorquerFault(bool f) { mtq_.injectFault(f); }

    // Ground commands
    void setTargetAttitude(const Quaternion<BodyFrame, InertialFrame>& q) {
        target_.attitude = q.normalized();
    }
    [[nodiscard]] const Quaternion<BodyFrame, InertialFrame>& targetAttitude() const noexcept {
        return target_.attitude;
    }
    // Force a mode (SET_ADCS_MODE).  The state machine continues from there,
    // so an unsafe request (e.g. FINE_POINTING while tumbling) is undone on
    // the next step.
    void commandMode(ADCSMode m) noexcept;
    // Enable/disable an actuator (ENABLE_/DISABLE_ACTUATOR).  A disabled
    // actuator produces no torque but is not treated as failed.
    // idx 0–2: reaction wheels X/Y/Z, 3: magnetorquer.  Returns false if idx invalid.
    bool setActuatorEnabled(int idx, bool enabled) noexcept;
    [[nodiscard]] bool actuatorEnabled(int idx) const noexcept;

private:
    Config        cfg_;
    SatelliteState state_;
    SatelliteState target_;  // desired attitude

    InertiaTensor I_;
    RigidBody3D   dynamics_;
    OrbitModel    orbit_;
    AerodynamicDrag aero_;

    Gyroscope     gyro_;
    Magnetometer  magnetometer_;
    SunSensor     sunSensor_;
    StarTracker   starTracker_;

    ReactionWheel rw_[3];    // X, Y, Z axis wheels
    Magnetorquer  mtq_;      // single 3-axis magnetorquer model
    bool          rwEnabled_[3]{true, true, true};
    bool          mtqEnabled_{true};

    EKF  ekf_;
    BDotController       bdot_;
    QuaternionController qctrl_;
    MomentumDesaturation mdesat_;  // momentum unloading via magnetorquer

    Scheduler     scheduler_;
    Watchdog      watchdog_;
    FaultManager  faults_;
    ADCSMode      mode_;
    double        timeInMode_{0.0};
    bool          eclipse_{false};

    // Update fault flags from sensor validity and actuator health.
    void detectFaults(const SensorPacket& sensors);
    void setMode(ADCSMode m) noexcept;
};

}  // namespace cubesat
