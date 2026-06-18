#include "EKF.h"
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

// ---- EKF implementation ----

EKF::EKF() : p_(Params{}) {}
EKF::EKF(Params p) : p_(p) {}

void EKF::predict(const GyroMeasurement& gyro, double dt) {
    if (!gyro.valid) return;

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
    // Attitude error transition (3×3): Φ_att = I − [ω×]·dt
    // Bias block is identity; coupling bias→att is −I·dt (small, ignored)
    const double Fa[9] = {
        1,      oz*dt, -oy*dt,
       -oz*dt,  1,      ox*dt,
        oy*dt, -ox*dt,  1
    };
    // Build full 6×6 Φ (block-diagonal simplification)
    double Phi[36]{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) {
            Phi[i*6+j]         = Fa[i*3+j];   // att-att
            Phi[(i+3)*6+(j+3)] = (i==j?1.0:0.0); // bias-bias = I
        }

    // P = Phi * P * Phi^T + Q
    double Ptmp[36]{};
    const double P_arr[36] = {
        state_.P[0],  state_.P[1],  state_.P[2],  state_.P[3],  state_.P[4],  state_.P[5],
        state_.P[6],  state_.P[7],  state_.P[8],  state_.P[9],  state_.P[10], state_.P[11],
        state_.P[12], state_.P[13], state_.P[14], state_.P[15], state_.P[16], state_.P[17],
        state_.P[18], state_.P[19], state_.P[20], state_.P[21], state_.P[22], state_.P[23],
        state_.P[24], state_.P[25], state_.P[26], state_.P[27], state_.P[28], state_.P[29],
        state_.P[30], state_.P[31], state_.P[32], state_.P[33], state_.P[34], state_.P[35]
    };
    double PhiP[36]{};
    m6x6_mul(Phi, P_arr, PhiP);
    // PhiP * Phi^T
    double PhiT[36]{};
    for (int i=0;i<6;++i) for(int j=0;j<6;++j) PhiT[i*6+j] = Phi[j*6+i];
    m6x6_mul(PhiP, PhiT, Ptmp);

    // Add process noise Q
    const double q_att  = p_.gyroNoise * p_.gyroNoise * dt;
    const double q_bias = p_.biasDrift * p_.biasDrift * dt;
    for (int i=0;i<3;++i) Ptmp[i*6+i]       += q_att;
    for (int i=3;i<6;++i) Ptmp[i*6+i]       += q_bias;
    for (std::size_t i=0;i<36;++i) state_.P[i] = Ptmp[i];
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
    const double H[18] = {
          0,     -h.z(),  h.y(),  0, 0, 0,
         h.z(),   0,     -h.x(),  0, 0, 0,
        -h.y(),  h.x(),   0,      0, 0, 0
    };

    // Save P before modification
    const double P_arr[36] = {
        state_.P[0],  state_.P[1],  state_.P[2],  state_.P[3],  state_.P[4],  state_.P[5],
        state_.P[6],  state_.P[7],  state_.P[8],  state_.P[9],  state_.P[10], state_.P[11],
        state_.P[12], state_.P[13], state_.P[14], state_.P[15], state_.P[16], state_.P[17],
        state_.P[18], state_.P[19], state_.P[20], state_.P[21], state_.P[22], state_.P[23],
        state_.P[24], state_.P[25], state_.P[26], state_.P[27], state_.P[28], state_.P[29],
        state_.P[30], state_.P[31], state_.P[32], state_.P[33], state_.P[34], state_.P[35]
    };

    // HP = H * P  (3×6)
    double HP[18]{};
    for (int i=0;i<3;++i)
        for (int j=0;j<6;++j)
            for (int k=0;k<6;++k)
                HP[i*6+j] += H[i*6+k] * P_arr[k*6+j];

    // S = H * P * H^T + R  (3×3)
    double S[9]{};
    for (int i=0;i<3;++i)
        for (int j=0;j<3;++j) {
            S[i*3+j] = (i==j ? noiseVariance : 0.0);
            for (int k=0;k<6;++k)
                S[i*3+j] += HP[i*6+k] * H[j*6+k];
        }

    // S^-1 (3×3)
    const double det = S[0]*(S[4]*S[8]-S[5]*S[7])
                     - S[1]*(S[3]*S[8]-S[5]*S[6])
                     + S[2]*(S[3]*S[7]-S[4]*S[6]);
    if (std::abs(det) < 1e-30) return;
    const double invDet = 1.0 / det;
    const double Si[9] = {
        (S[4]*S[8]-S[5]*S[7])*invDet, (S[2]*S[7]-S[1]*S[8])*invDet, (S[1]*S[5]-S[2]*S[4])*invDet,
        (S[5]*S[6]-S[3]*S[8])*invDet, (S[0]*S[8]-S[2]*S[6])*invDet, (S[2]*S[3]-S[0]*S[5])*invDet,
        (S[3]*S[7]-S[4]*S[6])*invDet, (S[1]*S[6]-S[0]*S[7])*invDet, (S[0]*S[4]-S[1]*S[3])*invDet
    };

    // K = P * H^T * S^-1  (6×3)
    double PHT[18]{};
    for (int i=0;i<6;++i)
        for (int j=0;j<3;++j)
            for (int k=0;k<6;++k)
                PHT[i*3+j] += P_arr[i*6+k] * H[j*6+k];

    double K[18]{};
    for (int i=0;i<6;++i)
        for (int j=0;j<3;++j)
            for (int k=0;k<3;++k)
                K[i*3+j] += PHT[i*3+k] * Si[k*3+j];

    // δx = K * ν
    const double nu[3] = {innov.x(), innov.y(), innov.z()};
    double dx[6]{};
    for (int i=0;i<6;++i)
        for (int j=0;j<3;++j)
            dx[i] += K[i*3+j] * nu[j];

    // Apply attitude correction
    const double qw = state_.attitude.w(), qx = state_.attitude.x(),
                 qy = state_.attitude.y(), qz = state_.attitude.z();
    const double dw = 1.0, ddx = dx[0]*0.5, ddy = dx[1]*0.5, ddz = dx[2]*0.5;
    state_.attitude = Quaternion<BodyFrame, InertialFrame>{
        qw*dw - qx*ddx - qy*ddy - qz*ddz,
        qw*ddx + qx*dw + qy*ddz - qz*ddy,
        qw*ddy - qx*ddz + qy*dw + qz*ddx,
        qw*ddz + qx*ddy - qy*ddx + qz*dw
    }.normalized();

    state_.gyroBias = state_.gyroBias + Vector3<BodyFrame>{dx[3], dx[4], dx[5]};

    // P = (I - K*H) * P
    double KH[36]{};
    for (int i=0;i<6;++i)
        for (int j=0;j<6;++j)
            for (int k=0;k<3;++k)
                KH[i*6+j] += K[i*3+k] * H[k*6+j];

    for (std::size_t i=0;i<36;++i) state_.P[i] = 0;
    for (int i=0;i<6;++i)
        for (int j=0;j<6;++j) {
            double val = 0;
            for (int k=0;k<6;++k)
                val += ((i==k?1.0:0.0) - KH[i*6+k]) * P_arr[k*6+j];
            state_.P[static_cast<std::size_t>(i*6+j)] = val;
        }

    converged_ = true;
}

void EKF::update(const SensorPacket& meas, double dt) {
    predict(meas.gyro, dt);
    if (meas.magnetometer.valid && B_ref_.norm() > 1e-20)
        updateWithVector(meas.magnetometer.field, B_ref_, p_.magNoise * p_.magNoise);
    if (meas.sunSensor.valid && meas.sunSensor.sunVisible && sun_ref_.norm() > 1e-10)
        updateWithVector(meas.sunSensor.sunDirection, sun_ref_, p_.sunNoise * p_.sunNoise);
}

Quaternion<BodyFrame, InertialFrame> EKF::getAttitude()        const { return state_.attitude; }
Vector3<BodyFrame>                   EKF::getAngularVelocity() const { return omega_corrected_; }

void EKF::propagateCovariance(std::array<double,36>& /*P*/,
                               const std::array<double,9>& /*Phi*/,
                               double /*q_att*/, double /*q_bias*/)
{
    // Handled inline in predict() — kept for interface compatibility
}

}  // namespace cubesat
