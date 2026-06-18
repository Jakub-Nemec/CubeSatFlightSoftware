# Nominal Pointing Example

Satellite in FINE_POINTING mode: EKF converged, quaternion controller maintaining
target attitude over one orbit segment without faults.

## Scenario

- **Altitude**: 500 km circular
- **Duration**: 600 s (10 min)
- **Controller**: QuaternionController (PD, shortest-path)
- **Estimator**: EKF (magnetometer + sun sensor)

## Success criteria

- Orbit radius drift < 0.1 % over 10 min
- Attitude error < 5° at all times
- Zero scheduler overruns

## Run

```bash
./cmake-build-debug/cubesat_sim scenarios/nominal_mission.json
python3 tools/plot_telemetry.py --csv telemetry/nominal_mission.csv
```
