# Numeric model

Quanta, representation, error bounds, and update rates for the kernel.

## Quanta

Most quanta are powers of two. Dequantization by a power-of-two scale is exact in binary floating point, so round-trip error comes only from the quantization step. Mass uses a 1 g step, which is 1/1000 kg.

| Quantity | Quantum | Type |
|---|---|---|
| Position | 1/4096 m | `Math::PositionScalar` |
| Speed | 1/65536 m/s | `Math::SpeedScalar` |
| Direction, per axis | 15-bit fraction | `Math::DirectionAxisScalar` |
| Yaw rate | 1/65536 rad/s | `Math::YawRateScalar` |
| Angle | 1/65536 rad | `Math::AngleScalar` |
| Mass | 1 g | `Math::MassScalar` |
| Impulse | 1/65536 kg*m/s | `Math::ImpulseScalar` |
| Power | 1/1024 W | `Math::PowerScalar` |
| Contact normal force | 1/1024 N | `Contacts::ForceFractionBits = 10`; contract-v2 field and replay |
| Working-layer position | 1/2^24 m | `Math::WorkingPositionScalar` |
| Relock period | 60 ticks | `Math::RelockPeriodTicks` |

`BudgetPoint::NormalForceRaw` is a quantized contract/replay view at 1/1024 N. The solver uses the unquantized `ComputeNormalLoadNewtons` value so that rounding does not accumulate into speed drift. The PCMF receives the quantized field; its floating math does not inherit the kernel bitwise guarantee.

## Representation layers

| Layer | Representation | Purpose |
|---|---|---|
| Working layer | `WorkingState` / `FixedWorkingState` | Per-step computation with error-feedback residuals |
| State layer | `CanonicalState` (48-byte fixed-point) | Authoritative displacement, snapshots, rollback, network, hashing |
| Exchange layer | Explicit field order, little-endian 48 bytes | Replay frames, messages, golden vectors |

## Determinism scope

The kernel fixed-point path is bitwise on supported platforms. The PCMF uses floating softmax/iterations/pose and is **replay-deterministic by decision record**, not bitwise cross-platform. Replay includes top-k/order, quantized weights/phase, LOD/mode, plan/phase epoch, and prediction debt. See [Contract v2](../Architecture/ContractV2.md) and [Claim boundary](../Architecture/ClaimBoundary.md).

## Error bounds

For one quantization step: `|epsilon| <= q/2` and `sigma = q/sqrt(12)`.

| Source | Bound |
|---|---|
| Speed worst-case bias | `N * q_v` |
| Speed random walk | `q_v * sqrt(N/12)` |
| Direction worst-case | `v * sqrt(3) * (q_dir/2) * T` |
| Position quantization | `<= q_p/2` |
| Quantum dead zone | `v_min = q_p * R` |

`N` is the number of steps, `R` is the physics steps per second, `q_v` is the speed quantum, `q_p` is the position quantum, and `q_dir` is the direction quantum.

Error-feedback residual:

```text
working    = dequantize(state) + previous residual
canonical  = quantize(working)
residual   = working - dequantize(canonical)
```

The position residual is smaller than one position quantum. It carries across ticks and fills the dead zone.

## Update rates

| Concept | Role | Value |
|---|---|---|
| Physics rate `StepsPerSecond` | Integration step `dt = 1/P` | Default 60 Hz; configurable, at least 1 |
| Submission rate `TicksPerSecond` | State sampling and network tick | 20, 60, 64, or 128 tps; default 60 |

Scheduling:

```text
steps(k) = floor((k + 1) * P / T) - floor(k * P / T)
```

After `N` ticks the physics step count is `floor(N * P / T)`. The step count is determined by `(P, T, k)`.

## Position update

The integrator uses a trapezoidal rule:

```text
p[n+1] = p[n] + 1/2 * (v_impulse + v[n+1]) * dt
```

`v_impulse` is the velocity after the instantaneous impulse. `v[n+1]` is the velocity after sustained acceleration, damping, and gravity. Starting the trapezoid after the impulse gives the impulse term its full `v * dt` displacement. The rule is exact for constant acceleration and second-order accurate for linear damping.

## Energy projection

The energy increment of an impulse `J` at velocity `v` is:

```text
delta_E = J . v + |J|^2 / (2m)
```

The per-tick budget is `B = P * dt`. Define:

```text
L = J . v
Q = |J|^2 / (2m)
```

If `L < 0` and `0.5 * m * |v|^2 >= B`, the projection returns a zero impulse: braking cannot recover power budget. Otherwise, if `L + Q <= B`, the impulse passes unchanged. Otherwise the projected impulse is `alpha * J`, where:

```text
alpha = (-L + sqrt(L^2 + 4 * Q * B)) / (2 * Q)
```

Clamp `alpha` to `[0, 1]`. Non-finite inputs produce a zero impulse.

## Contact load

The normal load at contact `k` is:

```text
N_k = m * g * cos(theta_k) * s_k
cos(theta_k) = normalize(n_k) . normalize(up)
sum(s_k) = 1
```

`s_k` is the load share. The default static model gives every participant an equal share of `1/C`:

```text
N_k = m * g * cos(theta_k) / C
sum(N_k) = (m * g / C) * sum(cos(theta_k))
```

For a common normal direction, `sum(N_k) = m * g * cos(theta)`. The friction capacity is `sum(mu_k * N_k)`.

Compare the capacity with the tangential gravity impulse per step, `m * g * sin(theta) * dt`. On a single slope with a uniform coefficient, the stand-or-slide condition is `tan(theta) <= mu`.

The static normal impulse for a step is `N_k * dt`. The passive contact channel uses `J_d = min(J_hold + m * max(0, -v_d), cap_d)`, where `J_hold = N_k * dt` for the normal and `J_hold = 0` for the tangent.

## Units and dimensions

`HostConvention` converts each quantity by its dimension. A single length scale cannot be applied to a general vector.

| Quantity | Length power | Conversion |
|---|---|---|
| Position, velocity, acceleration, force, impulse | 1 | 1 host length = `ScaleNumerator/ScaleDenominator` m |
| Torque, angular impulse, energy, power | 2 | Factor `(ScaleNumerator/ScaleDenominator)^2` |
| Angular velocity, angular acceleration, mass, time | 0 | Independent of length scale |

Use `TransformAngularVelocity*` for angular velocity and `TransformTorque*` or `TransformAngularImpulse*` for torque and angular impulse. `TransformPseudoVector*` applies only to quantities with length power 1. Under the Unreal centimeter convention, 1 N*m is 10^4 host torque units. In the 1/2^24 raw domain the value does not divide exactly, so the round trip has an error of at most one host torque quantum.

## Floating point and fixed point

| Path | Guarantee |
|---|---|
| Floating point | Bitwise reproducible on the same binary and platform; builds fix `/fp:precise` or `-ffp-contract=off -fno-fast-math` |
| Fixed point | Integer state arithmetic; bitwise equality across platforms from fixed quanta and integer operations |
| Quantized interfaces | Snapshots, hashes, rollback, and messages are byte-comparable |
| Arithmetic interfaces | Platform differences are bounded by the floating-point policy and the fixed-point path |

Fixed working layer: position 1/2^24 m, velocity 1/2^24 m/s, damping factor 24-bit fraction, and direction normalization at 20 bits. Position uses 12 guard bits above the state layer. Velocity is reconstructed from state speed and direction, then shifted to the 1/2^24 working scale.
