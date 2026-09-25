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
| Flight software sees only sensor data | Mode logic and control laws use the EKF estimate and measurements — never the simulator's true state |
| Own Gaussian RNG on `mt19937_64` | `std::normal_distribution` differs between libstdc++ and libc++; ours gives the same run on every platform |
| Dependency injection via `Interfaces/` | Every sensor, actuator, and estimator is swappable — enables fault injection |

---

## Quick start

```bash
# Configure & build (warnings are errors; -DCUBESAT_WERROR=OFF to relax)
cmake -B cmake-build-debug -DCMAKE_BUILD_TYPE=Debug
cmake --build cmake-build-debug --parallel

# Run all 218 tests (213 unit/integration + 5 end-to-end scenario runs)
ctest --test-dir cmake-build-debug/tests --output-on-failure

# Run the default mission (1 h: detumble → fine pointing)
./cmake-build-debug/cubesat_sim

# Run a scenario — exit status 0 = all success criteria met
./cmake-build-debug/cubesat_sim scenarios/safe_mode.json

# Generate telemetry plots
python3 tools/plot_telemetry.py
open telemetry/telemetry.png     # macOS
```

`cubesat_sim [scenario.json] [--telemetry PATH] [--quiet]` — every simulation
parameter can be set from JSON. [`config/simulation.json`](config/simulation.json)
lists the complete schema with all defaults; unknown keys are rejected.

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
│  ┌──────────┐  ┌───────────┐  ┌──────────┐  ┌──────────────────┐  │
│  │Environment│  │  Sensors  │  │Estimation│  │    Control       │  │
│  │          │  │           │  │          │  │                  │  │
│  │ OrbitModel│  │ Gyroscope │  │  TRIAD   │  │ BDotController   │  │
│  │ B-field  │  │Magnetomtr │  │  EKF     │  │ QuaternionCtrl   │  │
│  │ GravGrad │  │ SunSensor │  │ (MEKF)   │  │ PIDController    │  │
│  │ AeroDrag │  │StarTracker│  │          │  │                  │  │
│  └──────────┘  └───────────┘  └──────────┘  └──────────────────┘  │
│                                                                     │
│  ┌──────────────────────────────────────────────────────────────┐  │
│  │                    Actuators                                  │  │
│  │   ReactionWheel ×3  (X/Y/Z axes)    Magnetorquer (3-axis)   │  │
│  └──────────────────────────────────────────────────────────────┘  │
│                                                                     │
│  ┌────────────┐  ┌──────────────┐  ┌─────────────────────────┐   │
│  │  Scheduler │  │ FaultManager │  │  ADCSMode state machine  │   │
│  │  100 Hz    │  │  + SafeMode  │  │  DETUMBLING→SAFE→COARSE  │   │
│  │ wall-clock │  │  + Watchdog  │  │  →FINE_POINTING          │   │
│  └────────────┘  └──────────────┘  └─────────────────────────┘   │
└─────────────────────────────────────────────────────────────────────┘

src/
├── Math/           Vector3<F>, Matrix3, Quaternion<From,To>, RK4
├── Common/         Constants, frame tags, deterministic RNG (mt19937_64 + own Gaussian)
├── Dynamics/       RigidBody3D (Euler equations incl. wheel momentum + quaternion kinematics)
├── Environment/    OrbitModel (+ eclipse, ecliptic Sun), tilted rotating dipole B-field,
│                   GravityGradient, AerodynamicDrag
├── Sensors/        Gyroscope, Magnetometer, SunSensor, StarTracker (5 Hz, rate-limited lock)
├── Actuators/      ReactionWheel (saturation + momentum), Magnetorquer
├── Estimation/     TRIAD, EKF (6-state MEKF: attitude + gyro bias; mag, Sun, star tracker)
├── Control/        BDotController, QuaternionController (rate-limited slew), PIDController,
│                   MomentumDesaturation, ADCSMode state machine
├── FlightSoftware/ FaultManager, SafeMode, Watchdog, ADCSManager
├── Telemetry/      TelemetryPacket, TelemetryManager (ring buffer → CSV), CommandHandler
└── Core/           FlightLoop, Scheduler (wall-clock deadline check), Scenario (JSON loader/runner)
```

See [`docs/`](docs/) for details: [architecture](docs/architecture.md),
[ADCS modes & control](docs/adcs.md), [estimation](docs/estimation.md),
[fault management](docs/fault_management.md), [telemetry & commands](docs/telemetry.md).

---

## ADCS mode state machine

Every forward transition needs ≥ 10 s in the current mode, and every forward
threshold has a wider backward threshold (hysteresis), so noise cannot make the
modes chatter.  All thresholds are configurable (`control.modes`).

```
                 |ω| < 0.02 rad/s
DETUMBLING  ─────────────────────────►  SAFE_MODE
     ▲          |ω| > 0.05 rad/s            │
     └──────────────────────────────────────┤ EKF converged & |ω| < 0.02
                                            ▼
                     error > 5°      COARSE_POINTING   (rate-limited slew ≤ 0.02 rad/s)
             ┌──────────────────────►       │
             │                              │ error < 2° & |ω| < 0.005
             │                              ▼
             └────────────────────── FINE_POINTING

Any mode ── hardware fault / watchdog ──► SAFE_MODE   (latched until RESET_FAULT)
COARSE/FINE ── EKF not converged or |ω| > 0.05 ──► SAFE_MODE
```

---

## Simulation output (sample)

```
$ ./cubesat_sim scenarios/nominal_mission.json
========================================
  CubeSat ADCS Simulator  v1.1
  Scenario: Nominal Mission Scenario
  Orbit: 500 km, i = 97.4 deg, 100 Hz flight loop
  Duration: 4800 s simulation time
========================================

t=  2312.3 s  DETUMBLING      -> SAFE_MODE        |omega|=0.0203 rad/s
t=  2322.3 s  SAFE_MODE       -> COARSE_POINTING  |omega|=0.0201 rad/s
t=  2494.8 s  COARSE_POINTING -> FINE_POINTING    |omega|=0.0024 rad/s

========================================
  Nominal Mission Scenario: PASS
  ...
  Success criteria:
    [PASS] state_must_be_finite               all states finite
    [PASS] mode_must_reach                    FINE_POINTING first at t = 2495 s (deadline 3000 s)
    [PASS] final_mode                         FINE_POINTING (expected FINE_POINTING)
    [PASS] fine_pointing_error_max_deg        max 0.1432° (limit 0.5°)
    [PASS] orbit_radius_drift_max_fraction    max drift 1.547e-13 (limit 0.001)
    [PASS] overrun_count_max                  0 overruns (max 0)
========================================
```

Typical performance (default 3U configuration, realistic actuators: 0.2 A·m²
magnetorquers, 2 mN·m / 12 mN·m·s wheels): detumbling from ~7°/s in ≈ 1500 s,
fine pointing error < 0.1°, EKF attitude error < 0.01° with the star tracker,
worst-case step time ≈ 50 µs of the 10 ms budget.

---

## Test coverage

218 tests — every module validated against a physical invariant, not just coverage,
plus complete missions (including a Monte Carlo over random tip-off, attitude and
target) and every scenario file run end-to-end through `cubesat_sim`.

| Test | Physics invariant verified |
|---|---|
| `RK4.HarmonicOscillatorOnePeriod` | Amplitude error O(h⁴) after one period |
| `RK4.ExponentialDecay` | Solution matches e^{−t} within RK4 truncation |
| `RigidBody3D.AngularMomentumConserved` | **L = I·ω** constant under zero torque |
| `RigidBody3D.KineticEnergyConserved` | **T = ½ω·Iω** constant under zero torque |
| `RigidBody3D.TotalMomentumConservedWithWheelMomentum` | **I·ω + h_w** constant in inertial frame (gyroscopic coupling) |
| `EarthMagneticField.PoleFieldIsTwiceEquatorField` | Dipole field ratio exactly 2 |
| `OrbitModel.EclipseFractionMatchesGeometry` | Shadow fraction = asin(R/r)/π |
| `ReactionWheel.SystemAngularMomentumConserved` | **I_body·ω_body + I_wheel·ω_wheel = 0** |
| `GravityGradient.RestoringTorqueCoefficient` | **τ_pitch ≈ −3n²(Iz−Ix)θ** within 10% |
| `EKF.ConvergesFromWrongInitialAttitude` | Attitude error < 5° after convergence |
| `EKF.CovarianceTraceDecreases` | Posterior uncertainty < prior (filter improving) |
| `EKF.EstimatesConstantGyroBias` | Constant gyro bias recovered within 10 % |
| `EKF.TriadInitialisationRemovesLargeInitialError` | 143° initial error → < 0.1° after one tick |
| `QuaternionController.ClosedLoopStabilizesAttitude` | 45° error → < 5° in 60 s |
| `FlightLoop.StepDoesNotAllocateHeap` | **0 heap allocations** on 100 Hz hot path |
| `SafeModeScenario.GyroFaultTriggersSafeMode` | Injected fault → SAFE_MODE on the next step, latched |
| `FlightLoop.WatchdogTripsOnRepeatedOverruns` | Missed deadlines → watchdog → SAFE_MODE |
| `FullMission.MonteCarloRandomInitialConditions` | Random tip-off/attitude/target → FINE, no chatter, error < 0.5° |
| `FullMission.DeterministicForSameSeed` | Same seed → bit-identical trajectory |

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

Each scenario defines initial conditions, scripted faults / ground commands and
success criteria; `cubesat_sim` exits with 0 only if all criteria pass (CTest runs
every scenario this way).

| Scenario | Description |
|---|---|
| `scenarios/detumbling.json` | ~7°/s tip-off, B-dot de-spin to < 0.02 rad/s |
| `scenarios/nominal_mission.json` | Full mission in SSO: detumble → 90° slew → fine pointing (< 0.5°) |
| `scenarios/safe_mode.json` | Gyro fails at 60 s → SAFE_MODE; recovery + `RESET_FAULT` → back to FINE |
| `scenarios/wheel_failure.json` | X wheel fails at 60 s → SAFE_MODE; ground disables the wheel |

---

## Dependencies

- CMake ≥ 3.20
- C++20 compiler (Clang ≥ 14 or GCC ≥ 12)
- Google Test, nlohmann/json (fetched automatically via FetchContent)
- Python ≥ 3.9 + `matplotlib`, `numpy`, `pandas` (analysis tools only)
- `lcov` + `genhtml` (local coverage report) or `gcovr` (CI)

## License

No license has been chosen yet — `LICENSE` is intentionally empty.
