#pragma once

#include "StateVector.h"
#include "Interfaces/IEstimator.h"
#include "DataModels/SensorMeasurements.h"
#include "Math/Vector3.h"
#include "Math/Quaternion.h"

namespace cubesat {

// Extended Kalman Filter for attitude determination.
//
// State:      [q (4), b_gyro (3)]   — attitude quaternion + gyro bias
// Error-state: [δφ (3), δb (3)]    — attitude error (rotation vector) + bias error
// Covariance: P (6×6) in error-state space
//
// Process model:
//   q_k+1  = q_k ⊗ Δq(ω_corrected · dt)
//   b_k+1  = b_k  (bias modelled as constant between measurements)
//
// Measurement models:
//   Vector (magnetometer direction, sun sensor):
//     h(x) = q^T * v_ref  — predicted body-frame unit vector,  H = [ [h×] | 0 ]
//   Attitude (star tracker):
//     δφ_meas = 2·vec(q̂* ⊗ q_meas)                            H = [  I₃  | 0 ]
//
// Initialisation: on the first tick with two non-parallel vector measurements
// (magnetometer + sun) the attitude is set by TRIAD, or directly from a star
// tracker solution, so the filter never has to converge from an arbitrary guess.
class EKF : public IEstimator {
public:
    struct Params {
        double gyroNoise{1e-4};     // [rad/s] gyro measurement noise sigma
        double biasDrift{1e-5};     // [rad/s/√s] gyro bias random-walk sigma
        double magNoise{1e-7};      // [T] magnetometer noise sigma
        double sunNoise{5e-3};      // [rad] sun-sensor noise sigma
        double starTrackerNoise{1e-4};  // [rad] star-tracker per-axis noise sigma
        bool   triadInit{true};     // initialise attitude from TRIAD / star tracker
        double convergedAttSigma{0.0175};  // [rad] 1-σ attitude uncertainty (≈1°) to declare convergence
    };

    EKF();
    explicit EKF(Params p);

    // IEstimator interface
    void update(const SensorPacket& meas, double dt) override;
    [[nodiscard]] Quaternion<BodyFrame, InertialFrame> getAttitude()        const override;
    [[nodiscard]] Vector3<BodyFrame>                   getAngularVelocity() const override;
    [[nodiscard]] bool isConverged() const override { return converged_; }

    // Set reference vectors (needed for measurement update)
    void setMagneticFieldRef(const Vector3<InertialFrame>& B) { B_ref_ = B; }
    void setSunDirectionRef(const Vector3<InertialFrame>& s)  { sun_ref_ = s; }

    [[nodiscard]] const EKFState& state() const { return state_; }

    // True once the attitude has been initialised from measurements.
    [[nodiscard]] bool isInitialized() const noexcept { return initialized_; }

private:
    Params   p_;
    EKFState state_;
    bool     converged_{false};
    bool     initialized_{false};

    Vector3<InertialFrame> B_ref_;    // magnetic field reference in inertial frame
    Vector3<InertialFrame> sun_ref_;  // sun direction reference in inertial frame

    // Saved corrected angular velocity (for getAngularVelocity())
    Vector3<BodyFrame> omega_corrected_;

    void predict(const GyroMeasurement& gyro, double dt);
    void updateWithVector(const Vector3<BodyFrame>& meas,
                          const Vector3<InertialFrame>& ref,
                          double noiseVariance);
    void updateWithAttitude(const Quaternion<BodyFrame, InertialFrame>& q_meas,
                            double noiseVariance);

    // Generic error-state correction: δx = K·ν, Joseph-form covariance update.
    // H is 3×6 row-major, nu the 3-element innovation, R = noiseVariance·I₃.
    void correct(const std::array<double,18>& H, const std::array<double,3>& nu,
                 double noiseVariance);

    // Try to initialise the attitude from this tick's measurements.
    void tryInitialize(const SensorPacket& meas);

    // Enforce P = Pᵀ against round-off drift.
    static void symmetrize(std::array<double,36>& P) noexcept;

    // Re-evaluate converged_ from the attitude block of P.
    void updateConvergence() noexcept;
};

}  // namespace cubesat
