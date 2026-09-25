# Safe Mode Example

Fault detection, safe mode and ground-commanded recovery after a gyroscope failure.

## Scenario

- **Start**: FINE_POINTING at rest
- **Fault**: gyroscope hard failure at t = 60 s, hardware recovers at t = 120 s
- **Ground**: `RESET_FAULT` at t = 150 s
- **Duration**: 600 s

## Run

```bash
./cmake-build-debug/cubesat_sim scenarios/safe_mode.json
python3 tools/mission_replay.py --csv telemetry/safe_mode.csv
```

## Key events

| Time | Event |
|------|-------|
| t = 0 s | FINE_POINTING |
| t = 60 s | Gyro fails → GYRO_FAILURE latched → SAFE_MODE on the next step |
| t = 120 s | Gyro works again — fault stays latched, ADCS stays in SAFE_MODE |
| t = 150 s | `RESET_FAULT` → SAFE_MODE → COARSE_POINTING |
| t ≈ 160 s | COARSE_POINTING → FINE_POINTING |

Success criteria: SAFE_MODE reached by t = 61 s, final mode FINE_POINTING.
