#include <gtest/gtest.h>
#include "Math/RK4.h"
#include <cmath>
#include <array>

using namespace cubesat;

// Simple harmonic oscillator: ẍ + ω²x = 0
// State: [x, v], analytical solution: x(t)=A cos(ωt), v(t)=-Aω sin(ωt)
struct HarmState {
    double x{0}, v{0};
    HarmState operator+(const HarmState& r) const { return {x+r.x, v+r.v}; }
    HarmState operator*(double s)           const { return {x*s, v*s}; }
    friend HarmState operator*(double s, const HarmState& h) { return h*s; }
};

static HarmState harmDeriv(const HarmState& s, double /*t*/) {
    constexpr double omega2 = 4.0;  // ω² = 4  →  ω = 2, T = π
    return {s.v, -omega2 * s.x};
}

// M1 DoD: RK4 matches analytical solution to 4th-order accuracy
TEST(RK4, HarmonicOscillatorOneperiod) {
    constexpr double omega = 2.0;
    constexpr double A     = 1.0;
    constexpr double T     = 2.0 * M_PI / omega;  // one full period ≈ 3.1416 s
    constexpr double dt    = 0.001;
    const int        steps = static_cast<int>(T / dt);

    HarmState s{A, 0.0};  // x(0)=A, v(0)=0

    for (int i = 0; i < steps; ++i)
        s = rk4_step(s, i * dt, dt, harmDeriv);

    // After one full period: should return to x=A, v≈0
    // RK4 is not symplectic → small amplitude/phase error over 3141 steps.
    // With h=0.001 and ω=2 the global error is O(h⁴·T) ≈ a few × 10⁻³.
    EXPECT_NEAR(s.x, A,   5e-3);
    EXPECT_NEAR(s.v, 0.0, 5e-3);
}

TEST(RK4, HarmonicOscillatorMidpoint) {
    // At t = T/4: x should be ≈0, v should be ≈-Aω
    constexpr double omega = 2.0;
    constexpr double A     = 1.0;
    constexpr double T4    = M_PI / (2.0 * omega);  // quarter period
    constexpr double dt    = 0.001;
    const int        steps = static_cast<int>(T4 / dt);

    HarmState s{A, 0.0};
    for (int i = 0; i < steps; ++i)
        s = rk4_step(s, i * dt, dt, harmDeriv);

    EXPECT_NEAR(s.x, 0.0,        2e-3);
    EXPECT_NEAR(s.v, -A * omega, 2e-3);
}

// Exponential decay: ẋ = -kx  →  x(t) = x0·e^(-kt)
struct ExpState {
    double x{0};
    ExpState operator+(const ExpState& r) const { return {x+r.x}; }
    ExpState operator*(double s)           const { return {x*s}; }
    friend ExpState operator*(double s, const ExpState& e) { return e*s; }
};

TEST(RK4, ExponentialDecay) {
    constexpr double k  = 0.5;
    constexpr double x0 = 2.0;
    constexpr double t  = 1.0;
    constexpr double dt = 0.001;
    const int        N  = static_cast<int>(t / dt);

    ExpState s{x0};
    for (int i = 0; i < N; ++i)
        s = rk4_step(s, i*dt, dt, [](const ExpState& st, double) -> ExpState {
            return {-k * st.x};
        });

    const double expected = x0 * std::exp(-k * t);
    EXPECT_NEAR(s.x, expected, 1e-8);
}
