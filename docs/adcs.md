# ADCS modes and control

## Mode state machine (`Control/ADCSMode`)

| From | To | Condition (all on *estimated* state) |
|---|---|---|
| any | SAFE_MODE | active hardware fault or watchdog trip |
| DETUMBLING | SAFE_MODE | \|ω\| < `detumble_exit_rate` (0.02 rad/s) and ≥ `min_dwell` (10 s) in mode |
| SAFE_MODE | DETUMBLING | \|ω\| > `detumble_entry_rate` (0.05 rad/s) |
| SAFE_MODE | COARSE_POINTING | EKF converged, \|ω\| < 0.02 rad/s, ≥ 10 s in mode |
| COARSE_POINTING | FINE_POINTING | error < `fine_entry_deg` (2°), \|ω\| < 0.005 rad/s, ≥ 10 s in mode |
| FINE_POINTING | COARSE_POINTING | error > `fine_exit_deg` (5°) |
| COARSE / FINE | SAFE_MODE | EKF not converged, or \|ω\| > 0.05 rad/s |

Hysteresis (entry ≠ exit thresholds) plus the dwell time keep noise near a threshold
from making the modes chatter; the Monte Carlo test asserts exactly three
transitions for a nominal mission.  A ground `SET_ADCS_MODE` command forces a mode;
the state machine continues from there, so an unsafe request is undone on the next
step.

## Control laws

| Mode | Actuators | Law |
|---|---|---|
| DETUMBLING | magnetorquer | B-dot `m = −k·Ḃ_meas` (k = 2·10⁵ A·m²·s/T), clamp 0.2 A·m² |
| SAFE_MODE | magnetorquer | B-dot × `safe_mode_bdot_scale`; wheels hold their speed |
| COARSE / FINE | reaction wheels | quaternion PD in rate-command form (below) |
| COARSE / FINE | magnetorquer | momentum dumping `m = K·(h_w × B)/|B|²`, K = 5·10⁻³ s⁻¹ |

Pointing law (`QuaternionController`, Kp = 3·10⁻³ N·m/rad, Kd = 2.5·10⁻² N·m·s/rad,
ωn ≈ 0.2 rad/s, ζ ≈ 1):

```
ω_cmd = sat(−(Kp/Kd)·q_err, max_slew_rate)      max_slew_rate = 0.02 rad/s
τ     = Kd·(ω_cmd − ω)                           clamped to the wheel torque (2 mN·m)
```

For small errors this is exactly `τ = −Kp·q_err − Kd·ω`; for large errors the slew
rate is capped.  Without the cap a 150° error saturated the PD and spun the
spacecraft past the 0.05 rad/s tumbling threshold, which dropped it back to
DETUMBLING.

## Actuator sizing (defaults)

| Actuator | Parameter | Value |
|---|---|---|
| Magnetorquer | max dipole | 0.2 A·m² |
| Reaction wheel ×3 | rotor inertia / max speed | 2·10⁻⁵ kg·m² / 600 rad/s → 12 mN·m·s |
| | max torque | 2 mN·m |

## Why the magnetic field model matters

B-dot and magnetic momentum dumping can only act perpendicular to **B**.  The
original model — an untilted dipole with an equatorial orbit — gives a constant
field direction, so one axis could never be detumbled and the gains had to be
inflated 25× (5 A·m² magnetorquers).  With the tilted dipole rotating with the
Earth and a 51.6° orbit the field direction sweeps around every orbit, and
realistic actuators detumble a 7°/s tip-off in about 1500 s.
