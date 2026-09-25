# Architecture

## Layers

```
cubesat_sim (main.cpp)          CLI: load scenario, run, print summary, exit status
   │
cubesat_scenario                Scenario JSON loader + runner (nlohmann/json)
   │  (Core/Scenario)           scripted faults / commands, telemetry, success criteria
   │
cubesat_core                    Flight software + simulated world — no JSON, no heap in step()
   ├── FlightSoftware/ADCSManager   mission-level facade used by the runner and CommandHandler
   ├── Core/FlightLoop              one 100 Hz cycle: environment → sensors → EKF → FDIR/modes
   │                                → control → actuators → dynamics → deadline check
   ├── Estimation, Control, FlightSoftware    "on-board" code: sees only sensor packets
   └── Environment, Dynamics, Sensors, Actuators   "truth" models of the simulated world
```

The split between *truth* and *flight software* is strict: mode logic and every
control law use the EKF estimate and sensor measurements.  The true state is only
used by the physics models and by the evaluation helpers
(`FlightLoop::truePointingErrorDeg()`, `estimationErrorDeg()`) that the scenario
runner uses to judge success criteria.

## One flight-loop step

| # | Stage | Details |
|---|---|---|
| 1 | Environment | RK4 two-body orbit, tilted dipole field rotating with the Earth, Sun on the ecliptic, cylindrical Earth shadow |
| 2 | Sensors | gyro (noise + bias random walk), magnetometer, Sun sensor (invalid in eclipse), star tracker (5 Hz, loses lock above 2°/s) |
| 3 | Estimation | MEKF predict with bias-corrected gyro, vector updates (mag, Sun), attitude update (star tracker) |
| 4 | FDIR + modes | latch hardware faults, then `transitionMode()` on estimated rate / pointing error |
| 5 | Control | B-dot (DETUMBLING, SAFE_MODE) or rate-limited quaternion PD + magnetic momentum dumping (COARSE, FINE) |
| 6 | Actuators + disturbances | wheels, magnetorquer (τ = m × B_true), gravity gradient, aerodynamic drag |
| 7 | Dynamics | RK4 Euler equations including the ω × h_wheels gyroscopic term |
| 8 | Deadline | wall-clock time of the step vs. 1/rate budget → Scheduler → Watchdog |

## Determinism

* Every noise source draws from its own `Random` (seeded from `rngSeed`, `+1`, `+2`, …).
* `Random` implements the Gaussian itself (Marsaglia polar method) on top of
  `std::mt19937_64`, whose output the C++ standard fixes bit-for-bit.
  `std::normal_distribution` is implementation-defined and would give different
  runs on libstdc++ (Linux CI) and libc++ (macOS).
* Wall-clock timing only affects the overrun counter/watchdog; with
  `timing.check_timing = false` a run is a pure function of its configuration
  (`FullMission.DeterministicForSameSeed`).

## Memory

`FlightLoop::step()` performs no heap allocation (`FlightLoop.StepDoesNotAllocateHeap`
intercepts `operator new`).  Telemetry is captured into a fixed ring buffer; the
runner flushes it to CSV outside the step whenever it is half full.

## Configuration

`FlightLoop::Config` holds every parameter with 3U-CubeSat defaults.  A scenario
file can override any of them — see [`config/simulation.json`](../config/simulation.json),
which lists the full schema with the default values (a test checks that the file
and the code agree).
