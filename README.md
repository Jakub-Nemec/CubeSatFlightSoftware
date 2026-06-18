# CubeSat Flight Software Simulator

A zero-allocation, deterministic CubeSat ADCS (Attitude Determination and Control System)
simulator written in modern C++20.  Architecture, numerics, and engineering discipline
match real flight software — frame-safety enforced at compile time, physics validated
against analytical invariants, hot path provably heap-free.

---

## Key design decisions

| Decision | Rationale |
|---|---|
| `Vector3<Frame>`, `Quaternion<From,To>` | Cross-frame arithmetic is a **compile error**, not a runtime bug |
| Hamilton quaternion convention | Industry standard (Markley & Crassidis §2.9) |
| Right-error MEKF | Avoids singularities; consistent with JPL/NASA practice |
| RK4 for all integrators | 4th-order accuracy, fixed step — predictable worst-case latency |
| Zero heap in hot path | Eliminates non-determinism; verified by `operator new` intercept test |
| Dependency injection via `Interfaces/` | Every sensor, actuator, and estimator is swappable — enables fault injection |

---

## Quick start

```bash
# Configure & build
cmake -B cmake-build-debug -DCMAKE_BUILD_TYPE=Debug
cmake --build cmake-build-debug --parallel

# Run all 132 tests
ctest --test-dir cmake-build-debug/tests --output-on-failure

# Run the simulator (6 000 s mission)
mkdir -p telemetry
./cmake-build-debug/cubesat_sim

# Generate telemetry plots
python3 tools/plot_telemetry.py
open telemetry/telemetry.png     # macOS
```

### Code coverage (requires lcov)

```bash
cmake -B cmake-build-coverage -DCMAKE_BUILD_TYPE=Debug -DENABLE_COVERAGE=ON
cmake --build cmake-build-coverage --parallel
ctest --test-dir cmake-build-coverage/tests
cmake --build cmake-build-coverage --target coverage
open cmake-build-coverage/coverage_html/index.html
```

---

## Architecture

```
┌─────────────────────────────────────────────────────────────────────┐
│                         FlightLoop  (100 Hz)                        │
│  ┌──────────┐  ┌───────────┐  ┌──────────┐  ┌──────────────────┐    │
│  │Environment│  │  Sensors  │  │Estimation│  │    Control      │    │
│  │          │  │           │  │          │  │                  │    │
│  │ OrbitModel│  │ Gyroscope │  │  TRIAD   │  │ BDotController  │    │
│  │ B-field  │  │Magnetomtr │  │  EKF     │  │ QuaternionCtrl   │    │
│  │ GravGrad │  │ SunSensor │  │ (MEKF)   │  │ PIDController    │    │
│  │ AeroDrag │  │StarTracker│  │          │  │                  │    │
│  └──────────┘  └───────────┘  └──────────┘  └──────────────────┘    │
│                                                                     │
│  ┌──────────────────────────────────────────────────────────────┐   │
│  │                    Actuators                                 │   │
│  │   ReactionWheel ×3  (X/Y/Z axes)    Magnetorquer (3-axis)    │   │
│  └──────────────────────────────────────────────────────────────┘   │
│                                                                     │
│  ┌────────────┐  ┌──────────────┐  ┌─────────────────────────┐      │
│  │  Scheduler │  │ FaultManager │  │  ADCSMode state machine │      │
│  │  100 Hz    │  │  + SafeMode  │  │  DETUMBLING→SAFE→COARSE │      │
│  │  overrun ✓ │  │  + Watchdog  │  │  →FINE_POINTING         │      │
│  └────────────┘  └──────────────┘  └─────────────────────────┘      │
└─────────────────────────────────────────────────────────────────────┘

src/
├── Math/           Vector3<F>, Matrix3, Quaternion<From,To>, RK4
├── Common/         Constants, unit tags, deterministic RNG (mt19937)
├── Dynamics/       RigidBody3D (Euler equations + quaternion kinematics)
├── Environment/    OrbitModel, EarthMagneticField, GravityGradient, AeroDrag
├── Sensors/        Gyroscope, Magnetometer, SunSensor, StarTracker
├── Actuators/      ReactionWheel (saturation + momentum), Magnetorquer
├── Estimation/     TRIAD, EKF (6-DOF error-state MEKF + gyro bias)
├── Control/        BDotController, QuaternionController, PIDController, MomentumDesaturation
├── FlightSoftware/ FaultManager, SafeMode, Watchdog, ADCSManager
├── Telemetry/      TelemetryPacket, TelemetryManager (CSV export)
└── Core/           FlightLoop, Scheduler (overrun detection)
```

---

## ADCS mode state machine

```
                  |ω| < 0.22 rad/s
DETUMBLING  ───────────────────────►  SAFE_MODE
                                          │
                              EKF converged & |ω| < 0.22
                                          │
                                          ▼
                              COARSE_POINTING  ◄─── attitude error > 10°
                                          │
                              EKF converged & error < 5°
                                          │
                                          ▼
                               FINE_POINTING

Any mode  ──── fault detected ────►  SAFE_MODE
```

---

## Simulation output (sample)

```
========================================
  CubeSat ADCS Simulator  v1.0
  Orbit: 400 km LEO, 100 Hz flight loop
  Duration: 6000 s simulation time
========================================

t=    0s  |omega|=0.6165 rad/s  alt=400.0 km  mode=DETUMBLING
t=  100s  |omega|=0.5836 rad/s  alt=400.0 km  mode=DETUMBLING
...

*** MODE CHANGE  t= 982.2 s  |omega|=0.2200 rad/s
    DETUMBLING  -->  SAFE_MODE

*** MODE CHANGE  t= 982.3 s  |omega|=0.2225 rad/s
    SAFE_MODE  -->  COARSE_POINTING

*** MODE CHANGE  t=1023.6 s  |omega|=0.2139 rad/s
    COARSE_POINTING  -->  FINE_POINTING

...
t= 5990s  |omega|=0.0004 rad/s  alt=400.0 km  mode=FINE_POINTING

========================================
  Simulation complete
  Final mode:  FINE_POINTING
  Final |omega|: 0.0004 rad/s
  Overruns:    0
========================================
```

---

## Test coverage

132 unit tests — every module validated against a physical invariant, not just coverage.

| Test | Physics invariant verified |
|---|---|
| `RK4.HarmonicOscillatorOnePeriod` | Amplitude error O(h⁴) after one period |
| `RK4.ExponentialDecay` | Solution matches e^{−t} within RK4 truncation |
| `RigidBody3D.AngularMomentumConserved` | **L = I·ω** constant under zero torque |
| `RigidBody3D.KineticEnergyConserved` | **T = ½ω·Iω** constant under zero torque |
| `ReactionWheel.SystemAngularMomentumConserved` | **I_body·ω_body + I_wheel·ω_wheel = 0** |
| `GravityGradient.RestoringTorqueCoefficient` | **τ_pitch ≈ −3n²(Iz−Ix)θ** within 10% |
| `EKF.ConvergesFromWrongInitialAttitude` | Attitude error < 5° after convergence |
| `EKF.CovarianceTraceDecreases` | Posterior uncertainty < prior (filter improving) |
| `QuaternionController.ClosedLoopStabilizesAttitude` | 45° error → < 5° in 60 s |
| `FlightLoop.StepDoesNotAllocateHeap` | **0 heap allocations** on 100 Hz hot path |
| `FaultManager.GyroFaultTriggersSafeMode` | Injected fault → SAFE_MODE, no crash |

---

## Analysis tools

```bash
# 5-panel diagnostic plot: |ω|, quaternion norm, EKF attitude error, wheel speeds, mode timeline
python3 tools/plot_telemetry.py [--csv telemetry/telemetry.csv] [--out telemetry/telemetry.png]

# Interactive live dashboard
python3 tools/telemetry_dashboard.py --csv telemetry/telemetry.csv

# Event timeline replay
python3 tools/mission_replay.py --csv telemetry/telemetry.csv
```

---

## Scenarios

| Scenario | Description |
|---|---|
| `scenarios/detumbling.json` | Post-launch tumble, B-dot de-spin |
| `scenarios/nominal_mission.json` | Full mission: detumble → fine pointing |
| `scenarios/safe_mode.json` | Gyro fault at t=30 s → SAFE_MODE recovery |
| `scenarios/wheel_failure.json` | Reaction wheel hard failure at t=60 s |

---

## Dependencies

- CMake ≥ 3.20
- C++20 compiler (Clang ≥ 14 or GCC ≥ 12)
- Google Test (fetched automatically via FetchContent)
- Python ≥ 3.9 + `matplotlib`, `numpy`, `pandas` (analysis tools only)
- `lcov` + `genhtml` (coverage report only)
