#pragma once

// Fourth-order Runge-Kutta integrator.
//
// Requirements on State:
//   State operator+(const State&)
//   State operator*(double)
//   friend State operator*(double, State)  — or the above is enough via symmetry
//
// Usage:
//   State next = rk4_step(current, t, dt,
//       [](const State& x, double t) -> State { return derivative(x, t); });
//
// No heap allocation.  The lambda or function object is passed by reference and
// inlined by the optimizer at -O2.

#include <functional>

namespace cubesat {

template <typename State>
[[nodiscard]] State rk4_step(
    const State& x,
    double t,
    double dt,
    const std::function<State(const State&, double)>& f)
{
    const State k1 = f(x,               t          );
    const State k2 = f(x + k1*(dt*0.5), t + dt*0.5 );
    const State k3 = f(x + k2*(dt*0.5), t + dt*0.5 );
    const State k4 = f(x + k3*dt,       t + dt     );
    return x + (k1 + k2*(2.0) + k3*(2.0) + k4) * (dt / 6.0);
}

// Convenience overload for callable objects that avoid std::function overhead
// (used in hot path — compiler can inline the lambda directly).
template <typename State, typename Func>
[[nodiscard]] State rk4_step(const State& x, double t, double dt, Func&& f) {
    const State k1 = f(x,               t         );
    const State k2 = f(x + k1*(dt*0.5), t + dt*0.5);
    const State k3 = f(x + k2*(dt*0.5), t + dt*0.5);
    const State k4 = f(x + k3*dt,       t + dt    );
    return x + (k1 + k2*(2.0) + k3*(2.0) + k4) * (dt / 6.0);
}

}  // namespace cubesat
