# Attitude estimation

## Multiplicative EKF (`Estimation/EKF`)

* **State**: attitude quaternion q (body → inertial) and gyro bias b.
* **Error state**: δx = [δφ, δb] (6), right-multiplicative: q = q̂ ⊗ δq(δφ).
* **Covariance**: 6×6, updated in Joseph form and explicitly symmetrised.

### Prediction

```
ω̂ = ω_gyro − b̂
q̂ ← q̂ ⊗ δq(ω̂·dt)

Φ = | I − [ω̂×]·dt   −I·dt |        Q = diag(σ_g²·dt·I, σ_b²·dt·I)
    | 0              I    |
P ← Φ·P·Φᵀ + Q
```

The `−I·dt` block couples the bias to the attitude error; it is what makes the bias
observable.  Without it the attitude–bias cross-covariance stays zero and the bias
gain is identically zero (the bias was never estimated in v1.0).

When the gyro is invalid the state is not propagated but Q is still added, so
uncertainty grows while rate data is missing.

### Measurement updates

| Sensor | Measurement | H | R |
|---|---|---|---|
| Magnetometer | unit vector B/\|B\| | [ [ĥ×] 0 ] | (σ_B/\|B\|)² · I |
| Sun sensor (not in eclipse) | unit vector | [ [ĥ×] 0 ] | σ_sun² · I |
| Star tracker (fresh solution) | δφ = 2·vec(q̂* ⊗ q_meas) | [ I 0 ] | σ_st² · I |

The magnetometer is used as a *direction*.  Feeding raw Tesla values gave
S ≈ 10⁻¹¹ and det(S) ≈ 10⁻³⁶; the old absolute guard `det < 10⁻³⁰` silently
rejected every magnetometer update, so v1.0 ran on the Sun sensor alone.  The
singularity test is now relative to the scale of S.

### Initialisation and convergence

On the first tick with a star-tracker solution, or with non-parallel magnetometer and
Sun vectors, the attitude is set directly (star tracker or TRIAD), so the filter never
has to converge from an arbitrary guess.  `isConverged()` is true while the largest
1-σ attitude uncertainty is below `convergedAttSigma` (1°).

### Performance (default mission)

* attitude estimation error < 0.01° with the star tracker, ≈ 0.1° during detumbling
  (star tracker has no lock above 2°/s);
* gyro bias random walk tracked continuously (`EKF.EstimatesConstantGyroBias`).

## TRIAD (`Estimation/TRIAD`)

Deterministic attitude from two vector pairs; the magnetometer is the primary
vector (more accurate direction than the coarse Sun sensor).  Used to initialise
the EKF.
