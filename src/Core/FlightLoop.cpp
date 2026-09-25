#include "FlightLoop.h"
#include "FlightSoftware/SafeMode.h"
#include <algorithm>
#include <chrono>
#include <cmath>

namespace cubesat {

namespace {

ReactionWheel makeWheel(const FlightLoop::Config& c, Vector3<BodyFrame> axis) {
    ReactionWheel::Params p{axis};
    p.momentOfInertia = c.rwInertia;
    p.maxSpeed        = c.rwMaxSpeed;
    p.maxTorque       = c.rwMaxTorque;
    return ReactionWheel{p};
}

// Angle between two attitudes [deg]
double angleBetweenDeg(const Quaternion<BodyFrame, InertialFrame>& a,
                       const Quaternion<BodyFrame, InertialFrame>& b) noexcept {
    const double d = a.w()*b.w() + a.x()*b.x() + a.y()*b.y() + a.z()*b.z();
    return 2.0 * std::acos(std::min(std::abs(d), 1.0)) * constants::RAD2DEG;
}

}  // namespace

FlightLoop::FlightLoop() : FlightLoop(Config{}) {}

FlightLoop::FlightLoop(const Config& cfg)
    : cfg_(cfg)
    , I_(InertiaTensor::diagonal(cfg.Ixx, cfg.Iyy, cfg.Izz))
    , dynamics_(I_)
    , orbit_(OrbitModel::circular(cfg.altitude, cfg.inclination))
    , aero_(cfg.aero)
    , gyro_(cfg.gyro, cfg.rngSeed)
    , magnetometer_(cfg.magnetometer, cfg.rngSeed + 1)
    , sunSensor_(cfg.sunSensor, cfg.rngSeed + 2)
    , starTracker_(cfg.starTracker, cfg.rngSeed + 3)
    , rw_{makeWheel(cfg, Vector3<BodyFrame>{1,0,0}),
          makeWheel(cfg, Vector3<BodyFrame>{0,1,0}),
          makeWheel(cfg, Vector3<BodyFrame>{0,0,1})}
    , mtq_(Magnetorquer::Params{cfg.mtqMaxDipole})
    , ekf_(cfg.ekf)
    , bdot_(BDotController::Params{cfg.bdotGain, cfg.mtqMaxDipole})
    , qctrl_(QuaternionController::Params{cfg.pointingKp, cfg.pointingKd, cfg.rwMaxTorque, cfg.maxSlewRate})
    , mdesat_(MomentumDesaturation::Params{cfg.desatGain, cfg.mtqMaxDipole})
    , scheduler_(cfg.loopRateHz, cfg.dt)
    , watchdog_(cfg.watchdog)
    , mode_(cfg.initialMode)
{
    state_.angularVelocity = cfg.initialAngularVelocity;
    state_.attitude = cfg.initialAttitude.normalized();
    state_.position = orbit_.position();
    state_.velocity = orbit_.velocity();
    target_.attitude = cfg.targetAttitude.normalized();
}

bool FlightLoop::step() {
    const auto t0 = cfg_.checkTiming ? std::chrono::steady_clock::now()
                                     : std::chrono::steady_clock::time_point{};
    const double dt = cfg_.dt;

    // 1. Environment update
    orbit_.step(dt);
    state_.position = orbit_.position();
    state_.velocity = orbit_.velocity();
    const double tOrbit = orbit_.time();

    const Vector3<InertialFrame> B_eci  = EarthMagneticField::fieldECI(state_.position, tOrbit, cfg_.magField);
    const Quaternion<InertialFrame, BodyFrame> q_I2B = state_.attitude.conjugate();
    const Vector3<BodyFrame>     B_body = q_I2B.rotate(B_eci);
    const Vector3<InertialFrame> sun_eci = orbit_.sunDirectionECI();
    const Vector3<BodyFrame>     sun_body = q_I2B.rotate(sun_eci);
    eclipse_ = cfg_.enableEclipse && orbit_.inEclipse();

    // 2. Sensor update
    gyro_.update(state_, dt);
    magnetometer_.update(state_, B_body, dt);
    sunSensor_.update(state_, sun_body, !eclipse_, dt);
    starTracker_.update(state_, dt);

    SensorPacket sensors;
    sensors.gyro         = gyro_.getMeasurement();
    sensors.magnetometer = magnetometer_.getMeasurement();
    sensors.sunSensor    = sunSensor_.getMeasurement();
    sensors.starTracker  = starTracker_.getMeasurement();
    if (!cfg_.useStarTracker) sensors.starTracker.fresh = false;

    // 3. State estimation.  The onboard field and Sun models are the same
    // analytic models the simulator uses as truth.
    ekf_.setMagneticFieldRef(B_eci);
    ekf_.setSunDirectionRef(sun_eci);
    ekf_.update(sensors, dt);

    // 4. Fault detection + mode transition.
    // Flight software only sees sensor data, so everything here uses the
    // EKF estimate (bias-corrected gyro rate), never the true state_.
    detectFaults(sensors);

    const auto q_est = ekf_.getAttitude();
    ModeConditions cond;
    cond.angularVelocityNorm = ekf_.getAngularVelocity().norm();
    cond.attitudeErrorDeg    = angleBetweenDeg(q_est, target_.attitude);
    cond.timeInModeS         = timeInMode_;
    cond.estimatorConverged  = ekf_.isConverged();
    cond.faultActive         = faultActive();
    setMode(transitionMode(mode_, cond, cfg_.modes));

    // 5. Control
    Vector3<BodyFrame> totalTorque{};

    // Physics: the torque produced is m × B_true.
    mtq_.setMagneticField(B_body);

    // Control laws use the magnetometer measurement, not the true field.
    const bool               magValid = sensors.magnetometer.valid;
    const Vector3<BodyFrame> B_meas   = sensors.magnetometer.field;
    if (!magValid)
        bdot_.reset();  // avoid a spurious Ḃ spike when the sensor comes back

    Vector3<BodyFrame> m_cmd{};
    Vector3<BodyFrame> wheelCmd{};  // torque command to the wheels (zero = hold speed)
    switch (mode_) {
    case ADCSMode::DETUMBLING:
        if (magValid) m_cmd = bdot_.compute(B_meas, dt);
        break;
    case ADCSMode::SAFE_MODE:
        // Survival: keep rates low with magnetorquers only
        if (magValid) m_cmd = bdot_.compute(B_meas, dt) * cfg_.safeModeBdotScale;
        break;
    case ADCSMode::COARSE_POINTING:
    case ADCSMode::FINE_POINTING: {
        SatelliteState est;
        est.attitude         = q_est;
        est.angularVelocity  = ekf_.getAngularVelocity();
        const Vector3<BodyFrame> tau_cmd = qctrl_.compute(est, target_, dt);
        // Negate: controller outputs desired spacecraft torque; wheel model applies -cmd to spacecraft
        wheelCmd = -tau_cmd;

        // Momentum desaturation: dump accumulated wheel angular momentum via magnetorquer.
        // Formula: m = K · (H_w × B) / |B|²  (positive K → torque opposing H_w)
        // The resulting MTQ torque disturbs the attitude; the reaction-wheel controller
        // compensates by decelerating the wheels, reducing stored momentum.
        if (magValid) m_cmd = mdesat_.compute(wheelMomentum(), B_meas);
        // Keep the B-dot filter primed for a later fall-back to SAFE/DETUMBLING
        if (magValid) (void)bdot_.compute(B_meas, dt);
        break;
    }
    }
    // Every wheel is commanded every cycle so a stale torque from an earlier
    // mode never keeps spinning it up; disabled wheels get zero torque.
    for (std::size_t i = 0; i < 3; ++i)
        totalTorque = totalTorque + rw_[i].applyTorque(rwEnabled_[i] ? wheelCmd : Vector3<BodyFrame>{});
    if (mtqEnabled_)
        totalTorque = totalTorque + mtq_.applyTorque(m_cmd);

    // 6. Environmental disturbances
    if (cfg_.enableGravGrad)
        totalTorque = totalTorque + GravityGradient::torque(state_.position, state_.attitude, I_);
    if (cfg_.enableAeroDrag)
        totalTorque = totalTorque + aero_.torque(state_.velocity, state_.attitude);

    // 7. Dynamics integration (wheel momentum couples gyroscopically)
    dynamics_.step(state_, totalTorque, dt, wheelMomentum());
    for (auto& rw : rw_) rw.step(dt);
    timeInMode_ += dt;

    // 8. Deadline check
    double execTime = 0.0;
    if (cfg_.checkTiming)
        execTime = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    const bool ok = scheduler_.tick(execTime);
    if (ok) {
        watchdog_.pet();
    } else {
        watchdog_.reportOverrun();
        if (watchdog_.hasFired())
            faults_.reportFault(FaultType::WATCHDOG, static_cast<uint32_t>(scheduler_.tickCount()));
    }
    return ok;
}

void FlightLoop::run(int nSteps) {
    for (int i = 0; i < nSteps; ++i)
        step();
}

void FlightLoop::detectFaults(const SensorPacket& sensors) {
    const auto tick = static_cast<uint32_t>(scheduler_.tickCount());

    // Hardware failures are latched until cleared by ground command.
    if (!sensors.gyro.valid)         faults_.reportFault(FaultType::GYRO_FAILURE, tick);
    if (!sensors.magnetometer.valid) faults_.reportFault(FaultType::MAG_FAILURE,  tick);
    if (!sensors.sunSensor.valid)    faults_.reportFault(FaultType::SUN_FAILURE,  tick);
    if (cfg_.useStarTracker && !sensors.starTracker.valid)
        faults_.reportFault(FaultType::STAR_TRACKER_FAILURE, tick);

    bool anySaturated = false;
    for (std::size_t i = 0; i < 3; ++i) {
        if (!rwEnabled_[i]) continue;  // commanded off by ground: not a failure
        if (!rw_[i].isOperational()) faults_.reportFault(FaultType::WHEEL_FAILURE, tick);
        anySaturated = anySaturated || rw_[i].isSaturated();
    }

    // Saturation is a transient condition, not a failure: track it live.
    if (anySaturated) faults_.reportFault(FaultType::WHEEL_SATURATED, tick);
    else              faults_.clearFault(FaultType::WHEEL_SATURATED);
}

bool FlightLoop::faultActive() const noexcept {
    return SafeMode::shouldActivate(faults_);
}

Vector3<BodyFrame> FlightLoop::wheelMomentum() const noexcept {
    Vector3<BodyFrame> h{};
    for (const auto& rw : rw_) h = h + rw.momentumVector();
    return h;
}

double FlightLoop::truePointingErrorDeg() const noexcept {
    return angleBetweenDeg(state_.attitude, target_.attitude);
}

double FlightLoop::estimationErrorDeg() const noexcept {
    return angleBetweenDeg(state_.attitude, ekf_.getAttitude());
}

void FlightLoop::injectSensorFault(SensorId s, bool failed) {
    switch (s) {
    case SensorId::GYRO:         gyro_.injectFault(failed);         break;
    case SensorId::MAGNETOMETER: magnetometer_.injectFault(failed); break;
    case SensorId::SUN_SENSOR:   sunSensor_.injectFault(failed);    break;
    case SensorId::STAR_TRACKER: starTracker_.injectFault(failed);  break;
    }
}

void FlightLoop::setMode(ADCSMode m) noexcept {
    if (m != mode_) {
        mode_ = m;
        timeInMode_ = 0.0;
    }
}

void FlightLoop::commandMode(ADCSMode m) noexcept {
    setMode(m);
}

bool FlightLoop::setActuatorEnabled(int idx, bool enabled) noexcept {
    if (idx >= 0 && idx < 3) {
        rwEnabled_[static_cast<std::size_t>(idx)] = enabled;
        return true;
    }
    if (idx == 3) {
        mtqEnabled_ = enabled;
        return true;
    }
    return false;
}

bool FlightLoop::actuatorEnabled(int idx) const noexcept {
    if (idx >= 0 && idx < 3) return rwEnabled_[static_cast<std::size_t>(idx)];
    if (idx == 3) return mtqEnabled_;
    return false;
}

}  // namespace cubesat
