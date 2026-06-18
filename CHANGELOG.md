# Changelog

All notable changes to CubeSat Flight Software Simulator are documented here.
Format follows [Keep a Changelog](https://keepachangelog.com/en/1.0.0/).

---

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
