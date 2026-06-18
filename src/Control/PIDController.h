#pragma once

#include "Math/Vector3.h"
#include "Common/Types.h"

namespace cubesat {

// Single-axis PID controller operating on a scalar error signal.
class PIDController {
public:
    struct Gains {
        double Kp{1.0};
        double Ki{0.0};
        double Kd{0.0};
        double maxOutput{1.0};  // saturation [N·m]
        double maxIntegral{0.1}; // integrator anti-windup limit
    };

    PIDController() : g_({}) {}
    explicit PIDController(Gains g) : g_(g) {}

    // Compute output for scalar error.  dt [s].
    double compute(double error, double dt);

    void reset() { integral_ = 0; prevError_ = 0; }

    [[nodiscard]] double integral() const noexcept { return integral_; }

private:
    Gains  g_;
    double integral_{0.0};
    double prevError_{0.0};
};

// Three-axis PID controller — wraps three PIDController instances.
class PIDController3 {
public:
    explicit PIDController3(PIDController::Gains g) : x_(g), y_(g), z_(g) {}
    PIDController3(PIDController::Gains gx,
                   PIDController::Gains gy,
                   PIDController::Gains gz) : x_(gx), y_(gy), z_(gz) {}

    Vector3<BodyFrame> compute(const Vector3<BodyFrame>& error, double dt);
    void reset() { x_.reset(); y_.reset(); z_.reset(); }

private:
    PIDController x_, y_, z_;
};

}  // namespace cubesat
