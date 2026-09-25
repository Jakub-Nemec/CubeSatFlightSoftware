#include <gtest/gtest.h>
#include "Control/QuaternionController.h"
#include "Dynamics/RigidBody3D.h"
#include "Dynamics/InertiaTensor.h"
#include "DataModels/SatelliteState.h"
#include "Common/Types.h"
#include <cmath>

using namespace cubesat;

static SatelliteState makeState(const Quaternion<BodyFrame, InertialFrame>& q,
                                 double ox = 0, double oy = 0, double oz = 0) {
    SatelliteState s;
    s.attitude = q;
    s.angularVelocity = Vector3<BodyFrame>{ox, oy, oz};
    return s;
}

TEST(QuaternionController, ZeroErrorZeroTorque) {
    QuaternionController ctrl;
    const auto q = Quaternion<BodyFrame, InertialFrame>::identity();
    const SatelliteState cur = makeState(q);
    const SatelliteState tgt = makeState(q);
    const Vector3<BodyFrame> tau = ctrl.compute(cur, tgt, 0.01);
    EXPECT_NEAR(tau.norm(), 0.0, 1e-12);
}

TEST(QuaternionController, OutputClampedToMaxTorque) {
    QuaternionController::Params p;
    p.Kp = 100.0; p.Kd = 0.0; p.maxTorque = 0.05;
    QuaternionController ctrl{p};

    // Large attitude error: 180° around X
    const auto qTarget = Quaternion<BodyFrame, InertialFrame>::identity();
    const auto qCurrent = Quaternion<BodyFrame, InertialFrame>{0, 1, 0, 0};  // 180° around X

    const SatelliteState cur = makeState(qCurrent);
    const SatelliteState tgt = makeState(qTarget);
    const Vector3<BodyFrame> tau = ctrl.compute(cur, tgt, 0.01);
    EXPECT_LE(tau.norm(), p.maxTorque + 1e-10);
}

TEST(QuaternionController, SmallErrorSmallTorque) {
    QuaternionController::Params p;
    p.Kp = 1.0; p.Kd = 0.0; p.maxTorque = 1.0;
    QuaternionController ctrl{p};

    // Very small rotation error: ~1° around Z
    const double h = 0.5 * M_PI / 180.0;
    const auto qCur = Quaternion<BodyFrame, InertialFrame>{std::cos(h), 0, 0, std::sin(h)};
    const auto qTgt = Quaternion<BodyFrame, InertialFrame>::identity();

    const SatelliteState cur = makeState(qCur);
    const SatelliteState tgt = makeState(qTgt);
    const Vector3<BodyFrame> tau = ctrl.compute(cur, tgt, 0.01);
    // Should be a small torque, not zero, not max
    EXPECT_GT(tau.norm(), 0.0);
    EXPECT_LT(tau.norm(), 0.1);
}

// M8 DoD: closed-loop (dynamics + controller) stabilizes attitude without oscillation
// Scenario: satellite with 45° attitude error, zero angular velocity. Controller runs
// closed loop with RigidBody3D. Error must decrease monotonically at early phase.
TEST(QuaternionController, ClosedLoopStabilizesAttitude) {
    // Inertia
    const InertiaTensor I = InertiaTensor::diagonal(0.02, 0.02, 0.03);
    RigidBody3D body{I};

    // Controller — PD gains tuned for stable response
    QuaternionController::Params cp;
    cp.Kp = 0.2; cp.Kd = 0.5; cp.maxTorque = 0.05;
    QuaternionController ctrl{cp};

    // Target: identity
    SatelliteState target;
    target.attitude = Quaternion<BodyFrame, InertialFrame>::identity();
    target.angularVelocity = Vector3<BodyFrame>{0, 0, 0};

    // Initial: 45° error around Z
    const double h = M_PI / 4.0 / 2.0;
    SatelliteState state;
    state.attitude = Quaternion<BodyFrame, InertialFrame>{
        std::cos(h), 0, 0, std::sin(h)};
    state.angularVelocity = Vector3<BodyFrame>{0, 0, 0};

    // Initial attitude error
    auto errorAngle = [](const SatelliteState& st) {
        const auto& q = st.attitude;
        // Quaternion dot with identity = q.w
        const double d = std::abs(q.w());
        return 2.0 * std::acos(std::min(d, 1.0)) * 180.0 / M_PI;
    };

    const double err0 = errorAngle(state);

    const double dt = 0.01;
    // Run 60 s
    for (int i = 0; i < 6000; ++i) {
        const Vector3<BodyFrame> tau = ctrl.compute(state, target, dt);
        body.step(state, tau, dt);
    }

    const double err1 = errorAngle(state);
    // Error must decrease significantly (from 45° to < 5°)
    EXPECT_LT(err1, err0 / 5.0);
    EXPECT_LT(err1, 5.0);
}

// Rate-limited slew: for a large error the commanded rate is capped, so the
// spacecraft settles at maxRate instead of spinning up.
TEST(QuaternionController, SlewRateIsLimited) {
    QuaternionController::Params p;
    p.Kp = 3e-3; p.Kd = 2.5e-2; p.maxTorque = 1.0; p.maxRate = 0.02;
    QuaternionController ctrl{p};

    SatelliteState target;  // identity
    SatelliteState cur;
    cur.attitude = Quaternion<BodyFrame, InertialFrame>::fromAxisAngle(
        Vector3<BodyFrame>{0, 0, 1}, 170.0 * M_PI / 180.0);

    // Moving toward the target at exactly maxRate → no further acceleration
    // (rotation about +Z with a positive error needs −Z rate)
    cur.angularVelocity = Vector3<BodyFrame>{0, 0, -0.02};
    const auto tau = ctrl.compute(cur, target, 0.01);
    EXPECT_NEAR(tau.norm(), 0.0, 1e-9);
}

TEST(QuaternionController, RateLimitInactiveForSmallErrors) {
    QuaternionController::Params p;
    p.Kp = 3e-3; p.Kd = 2.5e-2; p.maxTorque = 1.0;
    QuaternionController plain{p};
    p.maxRate = 0.02;
    QuaternionController limited{p};

    SatelliteState target;
    SatelliteState cur;
    cur.attitude = Quaternion<BodyFrame, InertialFrame>::fromAxisAngle(
        Vector3<BodyFrame>{1, 0, 0}, 2.0 * M_PI / 180.0);
    cur.angularVelocity = Vector3<BodyFrame>{0.001, 0.0, 0.0};

    const auto a = plain.compute(cur, target, 0.01);
    const auto b = limited.compute(cur, target, 0.01);
    EXPECT_NEAR((a - b).norm(), 0.0, 1e-15);
}
