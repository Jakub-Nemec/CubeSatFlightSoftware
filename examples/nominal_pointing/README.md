# Nominal Pointing Example

Complete fault-free mission: detumbling, EKF convergence, a 90° slew to the target
attitude and fine pointing through eclipses.

## Scenario

- **Orbit**: 500 km sun-synchronous (97.4°)
- **Duration**: 4800 s
- **Target**: 90° about body Z (`[0.7071, 0, 0, 0.7071]`)
- **Controller**: rate-limited quaternion PD on reaction wheels + magnetic momentum dumping
- **Estimator**: MEKF with magnetometer, Sun sensor and star tracker

## Success criteria

- FINE_POINTING reached by t = 3000 s and held to the end
- True pointing error < 0.5° while in FINE_POINTING (after 60 s settling) — typically ≈ 0.15°
- Orbit radius drift < 0.1 %
- Zero scheduler overruns

## Run

```bash
./cmake-build-debug/cubesat_sim scenarios/nominal_mission.json
python3 tools/plot_telemetry.py --csv telemetry/nominal_mission.csv
```
