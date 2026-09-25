# Telemetry and commands

## Telemetry (`Telemetry/TelemetryManager`)

* Packets are captured into a fixed ring buffer of 1024 entries (no heap in the hot
  path).  The scenario runner captures one packet every `telemetry_interval_s`
  (1 s) and flushes whenever the buffer is half full (`needsFlush()`).
* If the buffer overflows before a flush, the oldest packets are dropped and
  counted (`droppedCount()`); rows are never corrupted.
* The CSV file is recreated for every run with exactly one header line.  Missing
  directories are created; failure to open the file is logged and reported by
  the runner.

### CSV columns

| Column | Meaning |
|---|---|
| `timestamp` | mission time [s] |
| `px,py,pz`, `vx,vy,vz` | ECI position [m] / velocity [m/s] |
| `qw,qx,qy,qz` | true attitude (body → inertial) |
| `ox,oy,oz` | true body rate [rad/s] |
| `qw_est … qz_est` | EKF attitude estimate |
| `bx_est,by_est,bz_est` | EKF gyro bias estimate [rad/s] |
| `rw_x,rw_y,rw_z` | wheel speeds [rad/s] |
| `mode` | 0 DETUMBLING, 1 SAFE_MODE, 2 COARSE_POINTING, 3 FINE_POINTING |
| `fault` | 1 if a fault forcing SAFE_MODE is active |
| `fault_mask` | bit *i* = FaultType *i + 1* active (GYRO, MAG, SUN, WHEEL_SATURATED, WHEEL_FAILURE, WATCHDOG, STAR_TRACKER) |

Tools: `tools/plot_telemetry.py` (5-panel plot), `tools/mission_replay.py` (event
timeline incl. decoded faults), `tools/telemetry_dashboard.py` (interactive).

## Commands (`Telemetry/CommandHandler`)

`dispatch()` returns `true` only if the command was executed; invalid or unsupported
commands are rejected and counted (`rejectedCount()`).

| Command | params | Effect |
|---|---|---|
| NOOP | — | none |
| SET_ADCS_MODE | [mode 0–3] | force mode (integer required) |
| SET_TARGET_ATT | [w, x, y, z] | new target attitude (finite, non-zero; normalised) |
| RESET_FAULT | — | clear latched faults and the watchdog |
| ENABLE_ACTUATOR / DISABLE_ACTUATOR | [idx] | 0–2 wheel X/Y/Z, 3 magnetorquer |
| SET_RW_SPEED, SET_MTQ_DIPOLE | — | **rejected**: direct actuator overrides are not supported |

Scenario files script commands with `"commands": [{ "time_s": …, "command": "…", "params": [...] }]`.
