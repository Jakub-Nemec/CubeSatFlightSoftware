# Reaction Wheel Failure Example

Demonstrates graceful degradation when one reaction wheel fails during fine-pointing.

## Scenario

- **Fault**: reaction wheel X hard failure at t = 60 s
- **Expected behaviour**: FaultManager detects fault → attitude control degrades
  (only two wheels + magnetorquers remain) → state stays finite → no crash
- **Duration**: 300 s

## Run

```bash
./cmake-build-debug/cubesat_sim scenarios/wheel_failure.json
python3 tools/plot_telemetry.py --csv telemetry/wheel_failure.csv
```

## Notes

With one wheel failed, full three-axis momentum storage is lost. The remaining
two wheels + magnetorquers provide reduced but non-zero control authority.
Attitude error increases after t = 60 s but the system remains operational.
