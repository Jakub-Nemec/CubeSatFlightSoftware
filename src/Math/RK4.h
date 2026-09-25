#pragma once

// Fourth-order Runge-Kutta integrator.
//
// Requirements on State:
//   State operator+(const State&)
//   State operator*(double)
//
// Usage:
//   State next = rk4_step(current, t, dt,
//       [](const State& x, double t) -> State { return derivative(x, t); });
//
// No heap allocation.  Any callable (lambda, function pointer, functor) is
// taken by forwarding reference so the optimizer can inline it at -O2.

namespace cubesat {

template <typename State, typename Func>
[[nodiscard]] State rk4_step(const State& x, double t, double dt, Func&& f) {
    const State k1 = f(x,               t         );
    const State k2 = f(x + k1*(dt*0.5), t + dt*0.5);
    const State k3 = f(x + k2*(dt*0.5), t + dt*0.5);
    const State k4 = f(x + k3*dt,       t + dt    );
    return x + (k1 + k2*(2.0) + k3*(2.0) + k4) * (dt / 6.0);
}

}  // namespace cubesat
