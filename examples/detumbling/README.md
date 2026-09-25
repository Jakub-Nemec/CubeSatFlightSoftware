# Detumbling Example

Demonstrates the B-Dot controller removing the tip-off rotation after deployment,
using magnetorquers only.

## Scenario

- **Initial state**: ω = [0.10, −0.06, 0.05] rad/s (≈ 7°/s tip-off)
- **Controller**: B-Dot (`m = −k·Ḃ_meas`, k = 2·10⁵), 0.2 A·m² magnetorquers
- **Orbit**: 400 km, 51.6° (tilted dipole field rotating with the Earth)
- **Success criteria**: SAFE_MODE reached by t = 2000 s, final |ω| < 0.02 rad/s

## Run

```bash
./cmake-build-debug/cubesat_sim scenarios/detumbling.json   # exit 0 = PASS
python3 tools/plot_telemetry.py --csv telemetry/detumbling.csv
```

## Physics

B-Dot commands a dipole proportional to −dB/dt in the body frame, which for a
rotating spacecraft is ≈ ω × B, so the torque m × B opposes the rotation — but
only perpendicular to B.  Detumbling therefore relies on the field direction
changing along the orbit (inclined orbit + tilted dipole).  With realistic
0.2 A·m² actuators the rate falls below 0.02 rad/s in ≈ 1500 s; the reaction
wheels then take over in COARSE_POINTING.
