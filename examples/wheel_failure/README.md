# Reaction Wheel Failure Example

Detection of a reaction-wheel failure during fine pointing and safe-mode survival.

## Scenario

- **Start**: FINE_POINTING at rest
- **Fault**: reaction wheel X hard failure at t = 60 s
- **Ground**: `DISABLE_ACTUATOR 0` at t = 120 s (wheel switched off, no longer monitored)
- **Duration**: 900 s

## Run

```bash
./cmake-build-debug/cubesat_sim scenarios/wheel_failure.json
python3 tools/plot_telemetry.py --csv telemetry/wheel_failure.csv
```

## Behaviour

FDIR latches WHEEL_FAILURE and drops to SAFE_MODE on the next step.  With only two
wheels three-axis pointing is not possible, so the ADCS stays in SAFE_MODE (no
`RESET_FAULT` is sent), where magnetorquer-only B-dot keeps the body rate low.

Success criteria: SAFE_MODE by t = 61 s, final |ω| < 0.02 rad/s (typically ≈ 0.001 rad/s).
