# Detumbling Example

Demonstrates the B-Dot controller desaturating a tumbling satellite after launch separation.

## Scenario

- **Initial state**: ω = [0.5, −0.3, 0.4] rad/s (typical post-separation tumble)
- **Controller**: B-Dot (`m = −k·Ḃ_body`), magnetorquers only
- **Success criterion**: |ω| < 0.05 rad/s within 10 minutes

## Run

```bash
./cmake-build-debug/cubesat_sim scenarios/detumbling.json
python3 tools/plot_telemetry.py --csv telemetry/detumbling.csv
```

## Physics

The B-Dot controller applies a magnetic dipole proportional to −dB/dt in body frame.
As ω decreases, the induced drag torque falls proportionally, giving approximately
exponential decay. At 400 km altitude, Earth's field is ≈ 3×10⁻⁵ T.
