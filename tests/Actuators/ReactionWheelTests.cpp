#include <gtest/gtest.h>
#include "Actuators/ReactionWheel.h"
#include "Common/Types.h"

using namespace cubesat;

static ReactionWheel makeXWheel() {
    ReactionWheel::Params p;
    p.spinAxis        = Vector3<BodyFrame>{1, 0, 0};
    p.momentOfInertia = 0.01;
    p.maxSpeed        = 500.0;
    p.maxTorque       = 0.01;
    return ReactionWheel{p};
}

TEST(ReactionWheel, InitialSpeedIsZero) {
    auto rw = makeXWheel();
    EXPECT_DOUBLE_EQ(rw.speed(), 0.0);
}

TEST(ReactionWheel, TorqueChangesSpeed) {
    auto rw = makeXWheel();
    const Vector3<BodyFrame> cmd{0.005, 0, 0};
    rw.applyTorque(cmd);
    rw.step(0.1);
    // After applying positive torque, speed should increase
    EXPECT_GT(rw.speed(), 0.0);
}

TEST(ReactionWheel, SaturationDetected) {
    auto rw = makeXWheel();
    // α = τ/I = 0.01/0.01 = 1 rad/s². Need 500 s to reach maxSpeed=500 rad/s.
    const Vector3<BodyFrame> cmd{0.01, 0, 0};
    for (int i = 0; i < 60000; ++i) {
        rw.applyTorque(cmd);
        rw.step(0.01);
    }
    EXPECT_TRUE(rw.isSaturated());
}

TEST(ReactionWheel, FaultInjection) {
    auto rw = makeXWheel();
    rw.injectFault(true);
    EXPECT_FALSE(rw.isOperational());
    const Vector3<BodyFrame> cmd{0.01, 0, 0};
    const Vector3<BodyFrame> tau = rw.applyTorque(cmd);
    // Failed wheel should produce zero torque
    EXPECT_NEAR(tau.norm(), 0.0, 1e-15);
}

// M5 DoD: reakční moment kola na strukturu má správné znaménko
// Pokud kolo dostane příkaz +τ, přidá -τ na těleso → zachování momentu hybnosti
TEST(ReactionWheel, ReactionTorqueOpposesCommand) {
    auto rw = makeXWheel();
    const Vector3<BodyFrame> cmd{0.005, 0, 0};
    const Vector3<BodyFrame> tau = rw.applyTorque(cmd);
    // Reakční moment na těleso je opačný ke zrychlení kola
    EXPECT_LT(tau.x(), 0.0);  // kolo se zrychluje +X → na těleso působí -X
    EXPECT_NEAR(tau.y(), 0.0, 1e-15);
    EXPECT_NEAR(tau.z(), 0.0, 1e-15);
}

// Celkový moment hybnosti soustavy (tělo + kolo) se zachovává
TEST(ReactionWheel, SystemAngularMomentumConserved) {
    auto rw = makeXWheel();
    const double Ibody = 0.1;  // body inertia around X

    // Initial angular velocity of body = 0, wheel speed = 0
    // L_total = Ibody * omega_body + I_wheel * omega_wheel = 0
    double omega_body = 0.0;
    const Vector3<BodyFrame> cmd{0.005, 0, 0};

    for (int i = 0; i < 100; ++i) {
        const Vector3<BodyFrame> tau = rw.applyTorque(cmd);
        // Body acceleration = tau.x / Ibody (simplified)
        omega_body += tau.x() / Ibody * 0.01;
        rw.step(0.01);
    }

    // Total: Ibody*omega_body + Iwheel*omega_wheel ≈ 0
    const double L_body  = Ibody * omega_body;
    const double L_wheel = 0.01  * rw.speed();   // Iwheel * omega_wheel
    EXPECT_NEAR(L_body + L_wheel, 0.0, 1e-6);
}

TEST(ReactionWheel, ResetClearsState) {
    auto rw = makeXWheel();
    const Vector3<BodyFrame> cmd{0.01, 0, 0};
    for (int i = 0; i < 100; ++i) {
        rw.applyTorque(cmd);
        rw.step(0.01);
    }
    rw.reset();
    EXPECT_DOUBLE_EQ(rw.speed(), 0.0);
}
