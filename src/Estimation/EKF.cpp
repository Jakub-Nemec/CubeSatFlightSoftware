#include "EKF.h"
#include "TRIAD.h"
#include "Common/Constants.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace cubesat {

// ---- small matrix helpers (stack only, no heap) ----

static void m6x6_mul(const double A[36], const double B[36], double C[36]) {
    std::memset(C, 0, 36 * sizeof(double));
    for (int i = 0; i < 6; ++i)
        for (int j = 0; j < 6; ++j)
            for (int k = 0; k < 6; ++k)
                C[i*6+j] += A[i*6+k] * B[k*6+j];
}

// q ⊗ δq(δφ) with δq ≈ [1, δφ/2], renormalised.
static Quaternion<BodyFrame, InertialFrame> applyRightError(
    const Quaternion<BodyFrame, InertialFrame>& q, double ex, double ey, double ez)
{
    const double qw = q.w(), qx = q.x(), qy = q.y(), qz = q.z();
    const double dw = 1.0, dx = ex*0.5, dy = ey*0.5, dz = ez*0.5;
    return Quaternion<BodyFrame, InertialFrame>{
        qw*dw - qx*dx - qy*dy - qz*dz,
        qw*dx + qx*dw + qy*dz - qz*dy,
        qw*dy - qx*dz + qy*dw + qz*dx,
        qw*dz + qx*dy - qy*dx + qz*dw
    }.normalized();
}

// ---- EKF implementation ----

EKF::EKF() : p_(Params{}) {}
EKF::EKF(Params p) : p_(p) {}

void EKF::predict(const GyroMeasurement& gyro, double dt) {
    const double q_att  = p_.gyroNoise * p_.gyroNoise * dt;
    const double q_bias = p_.biasDrift * p_.biasDrift * dt;

    if (!gyro.valid) {
        // No rate information: the state cannot be propagated, but uncertainty
        // still grows so that convergence is lost while the gyro is out.
        for (std::size_t i = 0; i < 3; ++i) state_.P[i*6+i] += q_att;
        for (std::size_t i = 3; i < 6; ++i) state_.P[i*6+i] += q_bias;
        updateConvergence();
        return;
    }

    // Correct gyro for estimated bias
    omega_corrected_ = gyro.angularVelocity - state_.gyroBias;
    const double ox = omega_corrected_.x();
    const double oy = omega_corrected_.y();
    const double oz = omega_corrected_.z();

    // Propagate quaternion: q_k+1 = q_k ⊗ dq(ω·dt)
    const double ang = std::sqrt(ox*ox + oy*oy + oz*oz) * dt;
    if (ang > 1e-12) {
        const double s  = std::sin(ang * 0.5) / ang * dt;
        const double cA = std::cos(ang * 0.5);
        // dq expressed in body frame; right-multiply onto q
        const auto& q = state_.attitude;
        const double qw = q.w(), qx = q.x(), qy = q.y(), qz = q.z();
        const double dw = cA, dx = ox*s, dy = oy*s, dz = oz*s;
        state_.attitude = Quaternion<BodyFrame, InertialFrame>{
            qw*dw - qx*dx - qy*dy - qz*dz,
            qw*dx + qx*dw + qy*dz - qz*dy,
            qw*dy - qx*dz + qy*dw + qz*dx,
            qw*dz + qx*dy - qy*dx + qz*dw
        }.normalized();
    }
    // Bias model: constant → bias unchanged

    // Propagate covariance  P_new = Φ·P·Φᵀ + Q
    // Error dynamics: δφ̇ = −[ω×]·δφ − δb,  δḃ = 0
    //   Φ = | I − [ω×]·dt   −I·dt |
    //       | 0              I    |
    // The −I·dt coupling is what makes the gyro bias observable through the
    // vector measurements — without it the bias gain is identically zero.
    const double Fa[9] = {
        1,      oz*dt, -oy*dt,
       -oz*dt,  1,      ox*dt,
        oy*dt, -ox*dt,  1
    };
    double Phi[36]{};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j)
            Phi[i*6+j] = Fa[i*3+j];      // att-att
        Phi[i*6+(i+3)]     = -dt;        // att-bias
        Phi[(i+3)*6+(i+3)] = 1.0;        // bias-bias = I
    }

    // P = Phi * P * Phi^T + Q
    double PhiP[36]{};
    m6x6_mul(Phi, state_.P.data(), PhiP);
    double PhiT[36]{};
    for (int i=0;i<6;++i) for(int j=0;j<6;++j) PhiT[i*6+j] = Phi[j*6+i];
    m6x6_mul(PhiP, PhiT, state_.P.data());

    // Add process noise Q
    for (std::size_t i=0;i<3;++i) state_.P[i*6+i] += q_att;
    for (std::size_t i=3;i<6;++i) state_.P[i*6+i] += q_bias;

    symmetrize(state_.P);
    updateConvergence();
}

void EKF::correct(const std::array<double,18>& H, const std::array<double,3>& nu,
                  double noiseVariance)
{
    // Save P before modification
    const std::array<double, 36> P_arr = state_.P;

    // HP = H * P  (3×6)
    double HP[18]{};
    for (std::size_t i=0;i<3;++i)
        for (std::size_t j=0;j<6;++j)
            for (std::size_t k=0;k<6;++k)
                HP[i*6+j] += H[i*6+k] * P_arr[k*6+j];

    // S = H * P * H^T + R  (3×3)
    double S[9]{};
    for (std::size_t i=0;i<3;++i)
        for (std::size_t j=0;j<3;++j) {
            S[i*3+j] = (i==j ? noiseVariance : 0.0);
            for (std::size_t k=0;k<6;++k)
                S[i*3+j] += HP[i*6+k] * H[j*6+k];
        }

    // S^-1 (3×3).  The singularity test is relative to the scale of S so it
    // works regardless of the measurement units.
    const double det = S[0]*(S[4]*S[8]-S[5]*S[7])
                     - S[1]*(S[3]*S[8]-S[5]*S[6])
                     + S[2]*(S[3]*S[7]-S[4]*S[6]);
    const double scale = S[0]*S[4]*S[8];
    if (!(std::abs(det) > 1e-12 * std::abs(scale)) || !std::isfinite(det)) return;
    const double invDet = 1.0 / det;
    const double Si[9] = {
        (S[4]*S[8]-S[5]*S[7])*invDet, (S[2]*S[7]-S[1]*S[8])*invDet, (S[1]*S[5]-S[2]*S[4])*invDet,
        (S[5]*S[6]-S[3]*S[8])*invDet, (S[0]*S[8]-S[2]*S[6])*invDet, (S[2]*S[3]-S[0]*S[5])*invDet,
        (S[3]*S[7]-S[4]*S[6])*invDet, (S[1]*S[6]-S[0]*S[7])*invDet, (S[0]*S[4]-S[1]*S[3])*invDet
    };

    // K = P * H^T * S^-1  (6×3)
    double PHT[18]{};
    for (std::size_t i=0;i<6;++i)
        for (std::size_t j=0;j<3;++j)
            for (std::size_t k=0;k<6;++k)
                PHT[i*3+j] += P_arr[i*6+k] * H[j*6+k];

    double K[18]{};
    for (int i=0;i<6;++i)
        for (int j=0;j<3;++j)
            for (int k=0;k<3;++k)
                K[i*3+j] += PHT[i*3+k] * Si[k*3+j];

    // δx = K * ν
    double dx[6]{};
    for (std::size_t i=0;i<6;++i)
        for (std::size_t j=0;j<3;++j)
            dx[i] += K[i*3+j] * nu[j];

    // Apply correction
    state_.attitude = applyRightError(state_.attitude, dx[0], dx[1], dx[2]);
    state_.gyroBias = state_.gyroBias + Vector3<BodyFrame>{dx[3], dx[4], dx[5]};

    // Joseph form: P = (I − K·H)·P·(I − K·H)ᵀ + K·R·Kᵀ
    // Keeps P symmetric positive semi-definite despite round-off, which the
    // short form (I − K·H)·P does not guarantee.
    double IKH[36]{};
    for (std::size_t i=0;i<6;++i)
        for (std::size_t j=0;j<6;++j) {
            double kh = 0;
            for (std::size_t k=0;k<3;++k)
                kh += K[i*3+k] * H[k*6+j];
            IKH[i*6+j] = (i==j ? 1.0 : 0.0) - kh;
        }

    double IKHP[36]{};
    m6x6_mul(IKH, P_arr.data(), IKHP);
    double IKHT[36]{};
    for (int i=0;i<6;++i) for(int j=0;j<6;++j) IKHT[i*6+j] = IKH[j*6+i];
    m6x6_mul(IKHP, IKHT, state_.P.data());

    // R = noiseVariance · I  →  K·R·Kᵀ = noiseVariance · K·Kᵀ
    for (std::size_t i=0;i<6;++i)
        for (std::size_t j=0;j<6;++j) {
            double kk = 0;
            for (std::size_t k=0;k<3;++k)
                kk += K[i*3+k] * K[j*3+k];
            state_.P[i*6+j] += noiseVariance * kk;
        }

    symmetrize(state_.P);
    updateConvergence();
}

void EKF::updateWithVector(const Vector3<BodyFrame>& meas,
                            const Vector3<InertialFrame>& ref,
                            double noiseVariance)
{
    // Predicted measurement: rotate reference to body frame
    const Quaternion<InertialFrame, BodyFrame> q_ItoB = state_.attitude.conjugate();
    const Vector3<BodyFrame> h = q_ItoB.rotate(ref);

    // Innovation
    const Vector3<BodyFrame> innov = meas - h;

    // Observation matrix H (3×6): H = [h×|0]  (positive skew of predicted body-frame measurement)
    // Derivation: h(q⊗δq(δφ)) ≈ h + [h×]·δφ  (right-error MEKF convention)
    const std::array<double,18> H = {
          0,     -h.z(),  h.y(),  0, 0, 0,
         h.z(),   0,     -h.x(),  0, 0, 0,
        -h.y(),  h.x(),   0,      0, 0, 0
    };
    correct(H, {innov.x(), innov.y(), innov.z()}, noiseVariance);
}

void EKF::updateWithAttitude(const Quaternion<BodyFrame, InertialFrame>& q_meas,
                              double noiseVariance)
{
    // Error quaternion δq = q̂* ⊗ q_meas (body-frame / right error), written out
    // as a raw Hamilton product.
    const auto& q = state_.attitude;
    const double aw =  q.w(), ax = -q.x(), ay = -q.y(), az = -q.z();  // q̂*
    const double bw = q_meas.w(), bx = q_meas.x(), by = q_meas.y(), bz = q_meas.z();
    const double ew = aw*bw - ax*bx - ay*by - az*bz;
    double ex = aw*bx + ax*bw + ay*bz - az*by;
    double ey = aw*by - ax*bz + ay*bw + az*bx;
    double ez = aw*bz + ax*by - ay*bx + az*bw;
    if (ew < 0.0) { ex = -ex; ey = -ey; ez = -ez; }  // shortest path

    // Small-angle rotation vector δφ ≈ 2·vec(δq)
    const std::array<double,18> H = {
        1, 0, 0, 0, 0, 0,
        0, 1, 0, 0, 0, 0,
        0, 0, 1, 0, 0, 0
    };
    correct(H, {2.0*ex, 2.0*ey, 2.0*ez}, noiseVariance);
}

void EKF::tryInitialize(const SensorPacket& meas) {
    if (initialized_ || !p_.triadInit) return;

    if (meas.starTracker.valid && meas.starTracker.fresh) {
        state_.attitude = meas.starTracker.attitude.normalized();
        initialized_ = true;
        return;
    }

    const bool haveMag = meas.magnetometer.valid && meas.magnetometer.field.norm() > 1e-12 &&
                         B_ref_.norm() > 1e-12;
    const bool haveSun = meas.sunSensor.valid && meas.sunSensor.sunVisible &&
                         meas.sunSensor.sunDirection.norm() > 1e-12 && sun_ref_.norm() > 1e-12;
    if (!haveMag || !haveSun) return;

    // Vectors too close to parallel give no usable attitude
    const double c = meas.magnetometer.field.normalized().dot(meas.sunSensor.sunDirection.normalized());
    if (std::abs(c) > std::cos(5.0 * constants::DEG2RAD)) return;

    // Magnetometer direction is the more accurate one → primary vector
    state_.attitude = TRIAD::compute(meas.magnetometer.field, B_ref_,
                                     meas.sunSensor.sunDirection, sun_ref_);
    initialized_ = true;
}

void EKF::update(const SensorPacket& meas, double dt) {
    tryInitialize(meas);
    predict(meas.gyro, dt);

    // The magnetometer is used as a direction measurement: both vectors are
    // normalised and the noise is converted to an angle (σ_dir ≈ σ_B / |B|).
    // Feeding raw Tesla values made S ~ 1e-11 and det(S) ~ 1e-36, so the old
    // absolute singularity guard rejected every magnetometer update.
    const double B_meas_norm = meas.magnetometer.field.norm();
    const double B_ref_norm  = B_ref_.norm();
    if (meas.magnetometer.valid && B_meas_norm > 1e-12 && B_ref_norm > 1e-12) {
        const double sigmaDir = p_.magNoise / B_ref_norm;
        updateWithVector(meas.magnetometer.field * (1.0 / B_meas_norm),
                         B_ref_ * (1.0 / B_ref_norm),
                         sigmaDir * sigmaDir);
    }
    if (meas.sunSensor.valid && meas.sunSensor.sunVisible && sun_ref_.norm() > 1e-10)
        updateWithVector(meas.sunSensor.sunDirection, sun_ref_, p_.sunNoise * p_.sunNoise);
    if (meas.starTracker.valid && meas.starTracker.fresh)
        updateWithAttitude(meas.starTracker.attitude, p_.starTrackerNoise * p_.starTrackerNoise);
}

Quaternion<BodyFrame, InertialFrame> EKF::getAttitude()        const { return state_.attitude; }
Vector3<BodyFrame>                   EKF::getAngularVelocity() const { return omega_corrected_; }

void EKF::symmetrize(std::array<double,36>& P) noexcept {
    for (std::size_t i = 0; i < 6; ++i)
        for (std::size_t j = i + 1; j < 6; ++j) {
            const double avg = 0.5 * (P[i*6+j] + P[j*6+i]);
            P[i*6+j] = avg;
            P[j*6+i] = avg;
        }
}

void EKF::updateConvergence() noexcept {
    // Converged when the largest 1-σ attitude uncertainty is below the threshold.
    double maxVar = 0.0;
    for (std::size_t i = 0; i < 3; ++i)
        maxVar = std::max(maxVar, state_.P[i*6+i]);
    converged_ = std::sqrt(maxVar) < p_.convergedAttSigma;
}

}  // namespace cubesat
