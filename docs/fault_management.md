# Fault detection, isolation and recovery (FDIR)

## Detected faults (`FlightSoftware/FaultManager`)

| FaultType | Detected when | Latched | Forces SAFE_MODE |
|---|---|---|---|
| GYRO_FAILURE | gyro measurement invalid | yes | yes |
| MAG_FAILURE | magnetometer measurement invalid | yes | yes |
| SUN_FAILURE | Sun sensor invalid (hardware; eclipse is *not* a fault) | yes | yes |
| WHEEL_FAILURE | an enabled wheel reports not operational | yes | yes |
| WATCHDOG | `watchdog_max_overruns` consecutive deadline misses | yes | yes |
| STAR_TRACKER_FAILURE | star tracker invalid | yes | no — EKF continues on mag + Sun |
| WHEEL_SATURATED | any wheel at max speed | no (live status) | no — handled by momentum dumping |

Detection runs every step before the mode transition, so a fault forces SAFE_MODE
on the very next step.  Latched faults stay active after the hardware recovers until
ground sends **RESET_FAULT**; a fault whose cause is still present is re-detected on
the next step.

## Safe mode

Magnetorquer-only B-dot keeps the body rate low; the wheels hold their speed.  The
EKF keeps running, and after RESET_FAULT the normal SAFE → COARSE → FINE sequence
brings the spacecraft back to pointing (`scenarios/safe_mode.json`).

## Deadline monitoring

`Scheduler` receives the measured wall-clock execution time of every step and counts
an overrun when it exceeds the budget `1 / loop_rate_hz` (10 ms).  `Watchdog` fires
after `watchdog_max_overruns` (5) consecutive overruns and raises the WATCHDOG fault.
A single late step is tolerated.  Typical step time in a Release build is 5–50 µs.

## Ground intervention

* `DISABLE_ACTUATOR idx` removes an actuator from control *and* from monitoring
  (a switched-off wheel is not reported as failed).
* `RESET_FAULT` clears all latched faults and the watchdog.
* `SET_ADCS_MODE` forces a mode.

## Testing

`tests/Integration/SafeModeScenarioTests.cpp`, `tests/FlightSoftware/*`,
`FlightLoop.WatchdogTripsOnRepeatedOverruns`, and the `safe_mode` and
`wheel_failure` scenarios run end-to-end by CTest.
