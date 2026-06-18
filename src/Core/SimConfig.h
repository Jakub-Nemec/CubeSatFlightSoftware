#pragma once

#include <cstdint>
#include <string>

namespace cubesat {

// Simulation configuration, loaded from JSON or set programmatically.
struct SimConfig {
    double   durationSeconds{600.0};   // total sim time [s]
    double   dt{0.01};                 // step size [s] (100 Hz = 0.01 s)
    uint64_t rngSeed{42};              // master RNG seed

    double   orbitAltitude{400e3};     // [m]
    double   orbitInclination{0.0};    // [rad]

    double   massKg{4.0};              // spacecraft mass [kg]
    double   IxxKgm2{0.05};
    double   IyyKgm2{0.06};
    double   IzzKgm2{0.08};

    bool     enableGravityGradient{true};
    bool     enableAeroDrag{true};
    bool     logTelemetry{true};
    std::string telemetryPath{"telemetry/telemetry.csv"};
};

}  // namespace cubesat
