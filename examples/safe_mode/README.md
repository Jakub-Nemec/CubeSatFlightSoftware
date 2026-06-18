# Safe Mode Example

Demonstrates fault detection and automatic SAFE_MODE transition when the gyroscope
fails mid-mission.

## Scenario

- **Fault**: gyroscope hard failure injected at t = 30 s
- **Expected behaviour**: FaultManager detects invalid measurement → SafeMode activates →
  mode transitions to SAFE_MODE → system continues without crash
- **Duration**: 120 s

## Run

```bash
./cmake-build-debug/cubesat_sim scenarios/safe_mode.json
python3 tools/mission_replay.py --csv telemetry/safe_mode.csv
```

## Key events

| Time | Event |
|------|-------|
| t=0 s | Normal COARSE_POINTING operation |
| t=30 s | Gyro fault injected → FaultManager raises GYRO_FAILURE |
| t=30+ s | SafeMode activates, mode → SAFE_MODE |
| t=120 s | End — no crash, state finite |
