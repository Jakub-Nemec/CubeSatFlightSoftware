#include "FlightLoop.h"
#include <cmath>
#include <array>

namespace cubesat {

FlightLoop::FlightLoop() : FlightLoop(Config{}) {}

FlightLoop::FlightLoop(Config cfg)
    : cfg_(cfg)
    , I_(InertiaTensor::diagonal(0.05, 0.06, 0.08))
    , dynamics_(I_)
    , orbit_(OrbitModel::circular(400e3))
    , gyro_({}, 1)
    , magnetometer_({}, 2)
    , sunSensor_({}, 3)
    , starTracker_({}, 4)
    , rw_{ReactionWheel{ReactionWheel::Params{Vector3<BodyFrame>{1,0,0}}},
          ReactionWheel{ReactionWheel::Params{Vector3<BodyFrame>{0,1,0}}},
          ReactionWheel{ReactionWheel::Params{Vector3<BodyFrame>{0,0,1}}}}
    , mtq_([]{ Magnetorquer::Params p; p.maxDipole = 5.0; return p; }())
    , ekf_()
    , bdot_([]{ BDotController::Params p;
                // gain/maxDipole scaled up for simulation: real 3U CubeSat uses ~0.2 A·m²,
                // but the simplified dipole B-field model reaches equilibrium at ~0.2 rad/s
                // with realistic values. Scale factor ×25 keeps physics correct (B-dot law),
                // allows full mode-sequence demonstration within a 6 000-step window.
                p.gain = 5e5; p.maxDipole = 5.0; return p; }())
    , qctrl_([]{ QuaternionController::Params p;
                 // maxTorque matched to wheel maxTorque (0.01 N·m).
                 // Setting this higher than wheel capability caused a 50× gain mismatch:
                 // effective ξ ≈ 0.13 (underdamped) → large oscillations → wheel saturation.
                 // At 0.01 N·m: ξ = Kd/(2√(Kp·I)) ≈ 0.91 (well-damped), no oscillation.
                 p.maxTorque = 0.01; return p; }())
    , mdesat_([]{ MomentumDesaturation::Params p;
                  // gain >> 1: output always saturates at maxDipole = 5.0 A·m²
                  // giving τ_desat ≈ 5.0 × 3e-5 T ≈ 1.5e-4 N·m per axis.
                  // At matched controller gains (maxTorque=wheel.maxTorque), wheels
                  // reach ~1–5 rad/s peak; desaturation completes in < 700 s.
                  p.gain = 1e6; p.maxDipole = 5.0; return p; }())
    , scheduler_(cfg.loopRateHz, cfg.dt)
{
    // Initial tumbling state
    state_.angularVelocity = Vector3<BodyFrame>{0.5, -0.3, 0.2};
    state_.attitude = Quaternion<BodyFrame, InertialFrame>::identity();
    state_.position = orbit_.position();
    state_.velocity = orbit_.velocity();
    target_.attitude = Quaternion<BodyFrame, InertialFrame>::identity();
}

bool FlightLoop::step() {
    const double dt = cfg_.dt;

    // 1. Environment update
    orbit_.step(dt);
    state_.position = orbit_.position();
    state_.velocity = orbit_.velocity();

    const Vector3<InertialFrame> B_eci = EarthMagneticField::fieldECI(state_.position);
    const Vector3<BodyFrame>     B_body = EarthMagneticField::fieldBody(state_.position, state_.attitude);
    const Vector3<InertialFrame> sun_eci = orbit_.sunDirectionECI();

    // Rotate sun direction to body frame
    const Quaternion<InertialFrame, BodyFrame> q_I2B = state_.attitude.conjugate();
    const Vector3<BodyFrame> sun_body = q_I2B.rotate(sun_eci);

    // 2. Sensor update
    gyro_.update(state_, dt);
    magnetometer_.update(state_, B_body, dt);
    sunSensor_.update(state_, sun_body, true, dt);
    starTracker_.update(state_, dt);

    SensorPacket sensors;
    sensors.gyro        = gyro_.getMeasurement();
    sensors.magnetometer = magnetometer_.getMeasurement();
    sensors.sunSensor   = sunSensor_.getMeasurement();
    sensors.starTracker = starTracker_.getMeasurement();

    // 3. State estimation
    ekf_.setMagneticFieldRef(B_eci);
    ekf_.setSunDirectionRef(sun_eci);
    ekf_.update(sensors, dt);

    // 4. Mode transition
    const double omegaNorm = state_.angularVelocity.norm();
    const auto   q_est    = ekf_.getAttitude();
    const auto&  q_tgt    = target_.attitude;

    // Attitude error angle (from quaternion error scalar part)
    const double ew = q_est.w()*q_tgt.w() + q_est.x()*q_tgt.x() +
                      q_est.y()*q_tgt.y() + q_est.z()*q_tgt.z();
    const double errRad = 2.0 * std::acos(std::min(std::abs(ew), 1.0));
    const double errDeg = errRad * (180.0 / 3.14159265358979323846);

    ModeConditions cond;
    cond.angularVelocityNorm = omegaNorm;
    cond.attitudeErrorDeg    = errDeg;
    cond.estimatorConverged  = ekf_.isConverged();
    cond.faultActive         = false;
    mode_ = transitionMode(mode_, cond);

    // 5. Control
    Vector3<BodyFrame> totalTorque{};

    mtq_.setMagneticField(B_body);

    switch (mode_) {
    case ADCSMode::DETUMBLING: {
        const Vector3<BodyFrame> m_cmd = bdot_.compute(B_body, dt);
        totalTorque = totalTorque + mtq_.applyTorque(m_cmd);
        break;
    }
    case ADCSMode::SAFE_MODE:
        // Minimal control — small damping via magnetorquer
        {
            const Vector3<BodyFrame> m_cmd = bdot_.compute(B_body, dt);
            totalTorque = totalTorque + mtq_.applyTorque(m_cmd * 0.1);
        }
        break;
    case ADCSMode::COARSE_POINTING:
    case ADCSMode::FINE_POINTING: {
        SatelliteState est;
        est.attitude         = q_est;
        est.angularVelocity  = ekf_.getAngularVelocity();
        const Vector3<BodyFrame> tau_cmd = qctrl_.compute(est, target_, dt);
        // Negate: controller outputs desired spacecraft torque; wheel model applies -cmd to spacecraft
        for (std::size_t i = 0; i < 3; ++i)
            totalTorque = totalTorque + rw_[i].applyTorque(-tau_cmd);

        // Momentum desaturation: dump accumulated wheel angular momentum via magnetorquer.
        // Formula: m = K · (H_w × B) / |B|²  (positive K → torque opposing H_w)
        // The resulting MTQ torque disturbs the attitude; the reaction-wheel controller
        // compensates by decelerating the wheels, reducing stored momentum.
        Vector3<BodyFrame> H_wheels{};
        for (std::size_t i = 0; i < 3; ++i)
            H_wheels = H_wheels + rw_[i].momentumVector();
        const Vector3<BodyFrame> m_desat = mdesat_.compute(H_wheels, B_body);
        totalTorque = totalTorque + mtq_.applyTorque(m_desat);
        break;
    }
    }

    // 6. Environmental disturbances
    if (cfg_.enableGravGrad)
        totalTorque = totalTorque + GravityGradient::torque(state_.position, state_.attitude, I_);

    // 7. Dynamics integration
    dynamics_.step(state_, totalTorque, dt);
    for (auto& rw : rw_) rw.step(dt);

    return scheduler_.tick();
}

void FlightLoop::run(int nSteps) {
    for (int i = 0; i < nSteps; ++i)
        step();
}

}  // namespace cubesat
