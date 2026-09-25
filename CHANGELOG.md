# Changelog

All notable changes to CubeSat Flight Software Simulator are documented here.
Format follows [Keep a Changelog](https://keepachangelog.com/en/1.0.0/).

---

## [1.1.0] — 2026-09-25

### Fixed
- **EKF**: magnetometer updates were silently rejected (raw Tesla values made det(S) ≈ 1e-36 < 1e-30 guard); now used as a normalised direction measurement and the singularity test is relative. Added the missing `-I·dt` attitude–bias coupling in Φ, so the gyro bias is actually estimated. Joseph-form covariance update with symmetrisation. Pointing error at t=6000 s drops from ~27° to < 0.01°.
- **EKF**: `isConverged()` requires 1-σ attitude uncertainty < 1° instead of flipping to true after the first update.
- **FlightLoop**: mode transitions use the EKF estimate instead of the true angular velocity; B-dot and momentum desaturation use the magnetometer measurement instead of the true field. Every wheel is commanded every cycle (a stale torque no longer keeps spinning a wheel after a mode change).
- **FlightLoop**: `injectRWFault` ignores out-of-range indices (negative index was UB).
- **Scheduler**: overrun detection compared two constants; it now measures the wall-clock execution time of each step against the 1/rate budget. `main` no longer prints a hard-coded `Overruns: 0`.
- **Telemetry**: ring-buffer overflow emitted corrupted rows — the oldest packets are now dropped and counted; the CSV is truncated per run with one header; missing directories are created.
- **Math**: `Vector3::normalized`, `Quaternion::normalized`, `Matrix3::inverse` no longer produce NaN/inf for degenerate input; `InertiaTensor` enforces symmetric positive definite.
- **Magnetic field**: sign of the dipole corrected (field at the equator points north).
- **Determinism**: own Gaussian (Marsaglia polar) on `mt19937_64` — `std::normal_distribution` differs between libstdc++ and libc++.
- **CMake**: `CMAKE_EXPORT_COMPILE_COMMANDS` set before targets are created, so clang-tidy sees all sources. **CI**: `$(nproc)` in `variables` was never expanded; JUnit report was never produced.
- **tools**: `telemetry_dashboard.py` read non-existent `bx/by/bz` columns; plot thresholds updated.

### Added
- Fault detection wired into the flight loop: sensor, wheel and watchdog faults are latched in `FaultManager` and force `SAFE_MODE`; wheel saturation and star-tracker loss are tracked but do not. `RESET_FAULT` clears latched faults.
- Physics: tilted dipole rotating with the Earth, 51.6° default orbit, Sun on the ecliptic, cylindrical eclipse model (Sun sensor dark in eclipse), aerodynamic drag torque, wheel gyroscopic coupling `ω × h_w`.
- Star tracker: body-frame noise rotation, 5 Hz solutions, loss of lock above 2°/s; used by the EKF as an attitude measurement. EKF attitude initialisation from TRIAD / star tracker.
- Realistic 3U actuators (0.2 A·m² magnetorquer, 2 mN·m / 12 mN·m·s wheels) and retuned gains; rate-limited slew in `QuaternionController`.
- Mode state machine with hysteresis, minimum dwell time, SAFE→DETUMBLING and COARSE/FINE→SAFE fall-backs; configurable `ModeThresholds`.
- JSON scenarios (`cubesat_sim scenario.json`, nlohmann/json): full configuration, scripted faults and ground commands, success criteria and exit status. `config/simulation.json` documents the complete schema.
- Commands `SET_ADCS_MODE`, `ENABLE_ACTUATOR`, `DISABLE_ACTUATOR`; parameter validation; unsupported commands rejected and counted.
- Telemetry `fault_mask` column; `mission_replay.py` shows decoded faults and fault-cleared events.
- Tests (132 → 218): full mission, Monte Carlo, determinism, momentum dumping, scenario loader, every scenario end-to-end via CTest, watchdog, star tracker, mode state machine, RNG, math guards, telemetry.
- CI: `-Werror` (option `CUBESAT_WERROR`), coverage job (GCC + gcovr), dependency cache. Docs in `docs/`.

### Changed
- Default mission lasts 3600 s; scenarios updated for realistic actuators.
- `ADCSManager::injectSensorFault` takes a `SensorId` enum instead of a string.

### Removed
- Unused `Units.h`, `CsvLogger`, `TimeManager`, `SimConfig`, stub `.cpp` files, empty `config/{orbit,sensors,actuators}.json`, RK4 `std::function` overload.
- `build/` and `compile_commands.json` from version control; added `.gitignore`.

## [1.0.0] — Initial release

### Added
- **Math/Types (M1)**: `Vector3<Frame>`, `Matrix3`, `Quaternion<From,To>` with frame-safe template parameters. Hamilton convention throughout. `rk4_step<State>` generic integrator.
- **State (M2)**: `SatelliteState`, `InertiaTensor` (symmetric positive-definite, Cholesky verified), `EKFState`.
- **Dynamics (M3)**: `RigidBody3D` — Euler rotational equations + quaternion kinematics integrated together via RK4. Zero heap in `step()`.
- **Environment (M4)**: `OrbitModel` (two-body RK4 propagator), `EarthMagneticField` (dipole, body + ECI frames), `GravityGradient` torque, `AerodynamicDrag`.
- **Actuators (M5)**: `ReactionWheel` (speed model, saturation, fault injection), `Magnetorquer` (dipole, `τ = m × B`).
- **Sensors (M6)**: `Gyroscope`, `Magnetometer`, `SunSensor`, `StarTracker` — all with Gaussian noise, deterministic seeding, fault injection.
- **Estimation (M7)**: `TRIAD` deterministic attitude initialiser; `EKF` 6-DOF error-state Multiplicative EKF (attitude quaternion + gyro bias). Fixed Jacobian sign (H = [h×], right-error convention).
- **Control (M8)**: `PIDController`, `QuaternionController` (shortest-path, clamped), `BDotController` (detumbling, `m = −k·Ḃ_body`).
- **ADCS Modes (M9)**: State machine DETUMBLING → SAFE_MODE → COARSE_POINTING → FINE_POINTING with deterministic, tested transitions.
- **Flight Software (M10)**: `Scheduler` (100 Hz, overrun detection), `FlightLoop` (zero-allocation hot path, verified by test).
- **Telemetry (M11)**: `TelemetryPacket`, `CommandHandler`.
- **Fault Management (M12)**: `FaultManager`, `SafeMode` (automatic SAFE_MODE on fault), `Watchdog`.
- **Scenarios (M13)**: JSON scenario files for detumbling, nominal mission, safe mode, wheel failure. Integration tests for all four.
- **Analysis Tools (M14)**: `plot_telemetry.py`, `telemetry_dashboard.py` (live), `mission_replay.py`.
- **Production (M15)**: README, CHANGELOG, Doxyfile, `.clang-format`, `.clang-tidy`, `.gitlab-ci.yml`.

### Fixed
- EKF Jacobian sign: observation matrix was `-[h×]`, corrected to `+[h×]` (MEKF right-error convention). Without this fix the filter diverged from any non-trivial initial error.
- TRIAD: was computing A_IB (inertial-to-body) instead of A_BI (body-to-inertial). Fixed by transposing the formula.
- CWG 1696: nested structs with NSDMI cannot be default-argument-initialised when the constructor is defined inside the outer class body. Fixed across 8 headers by splitting into default + explicit constructor overloads.
