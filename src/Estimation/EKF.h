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
// Measurement model (magnetometer + sun sensor):
//   h(x) = q^T * v_ref  — predicted body-frame measurement
//   z    = v_meas       — actual body-frame measurement
class EKF : public IEstimator {
public:
    struct Params {
        double gyroNoise{1e-4};     // [rad/s] gyro measurement noise sigma
        double biasDrift{1e-5};     // [rad/s/√s] gyro bias random-walk sigma
        double magNoise{1e-7};      // [T] magnetometer noise sigma
        double sunNoise{5e-3};      // [rad] sun-sensor noise sigma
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

private:
    Params   p_;
    EKFState state_;
    bool     converged_{false};

    Vector3<InertialFrame> B_ref_;    // magnetic field reference in inertial frame
    Vector3<InertialFrame> sun_ref_;  // sun direction reference in inertial frame

    // Saved corrected angular velocity (for getAngularVelocity())
    Vector3<BodyFrame> omega_corrected_;

    void predict(const GyroMeasurement& gyro, double dt);
    void updateWithVector(const Vector3<BodyFrame>& meas,
                          const Vector3<InertialFrame>& ref,
                          double noiseVariance);

    // P = A·P·A^T + Q  (6×6 operations)
    static void propagateCovariance(std::array<double,36>& P,
                                    const std::array<double,9>& Phi,
                                    double q_att, double q_bias);
};

}  // namespace cubesat
