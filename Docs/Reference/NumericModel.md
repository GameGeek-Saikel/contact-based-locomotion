# Numeric model

The quanta, the fixed-point representation, the drive-row counter, the energy ledger, the error bounds, and the update
rates. The drive mechanics are in [Drive model](../Architecture/DriveModel.md); the gates are in
[Drive numbers](../Architecture/DriveNumbers.md).

## 1. Quanta

Most quanta are powers of two. Dequantization by a power-of-two scale is exact in binary floating point, so a round trip
loses only the quantization step. Mass uses a 1 g step.

The kernel frame is L: `+X` forward, `+Y` right, `+Z` up, and gravity is `-Z`
([coordinate system](CoordinateSystem.md)).

| Quantity | Quantum | Type |
|---|---|---|
| Position | 1/4096 m | `Math::PositionScalar` |
| Speed | 1/65536 m/s | `Math::SpeedScalar` |
| Direction, per axis | Q0.15 | `Math::DirectionAxisScalar` |
| Yaw rate | 1/65536 rad/s | `Math::YawRateScalar` |
| Angle | 1/65536 rad | `Math::AngleScalar` |
| Mass | 1 g | `Math::MassScalar` |
| Impulse: remaining, delivered, brake, traction | 1/65536 kg m/s | `Math::ImpulseScalar` |
| Work | 1/1024 J | `Physics::WorkScalar` (int64 quanta) |
| Contact normal force | 1/1024 N | `Contacts::ForceFractionBits = 10` |
| Working-layer position | 1/2^24 m | `Math::WorkingPositionScalar` |
| Working-layer velocity | 1/2^24 m/s | `Math::WorkingVelocityScalar` |
| Row curve sample | Q16 signed | `int32` in the bank |
| Selection weight | Q16 | `uint16` in the directive |

The motion contract carries position and root as signed 20-bit fixed point with 12 fractional bits: quantum 1/4096 m,
range [-128, 128) m. The canonical state uses the same quantum; transport does not use a separate layout.

## 2. Representation

| Layer | Representation | Purpose |
|---|---|---|
| Working layer | `WorkingState` / `FixedWorkingState` | Per-step computation with error-feedback residuals |
| State layer | `CanonicalState` (48-byte fixed point) | Authoritative displacement, snapshots, rollback, hashing |
| Exchange layer | Explicit field order, little-endian 48 bytes | Replay frames, messages, golden vectors |

`CanonicalState` stores speed and direction separately (`v = speed * dir`), so the direction can be quantized,
renormalized, and interpolated without losing speed resolution. Position, speed, direction, yaw rate, and mass occupy
the 48 bytes; field offsets are frozen by static assertions.

`WorkingState` holds position and velocity in double precision plus position and velocity residuals.
`FixedWorkingState` holds the same values at 1/2^24 m and 1/2^24 m/s: position carries 12 guard bits above the state
layer, velocity is reconstructed from state speed and direction and shifted to the working scale. The fixed working
layer keeps a 24-bit damping fraction and 20-bit direction normalization.

```text
working    = dequantize(state) + previous residual
canonical  = quantize(working)
residual   = working - dequantize(canonical)
```

The position residual is smaller than one position quantum. It carries across ticks and fills the dead zone. The
velocity residual bound is the speed quantum plus `|v|` times the direction quantum, so it grows with speed and is
re derived every tick; it does not accumulate.

### 2.1 Tick quadrature

The drive rows are **sustained** impulses. The fixed step applies the full `dv = J / m` to the velocity and the
half-tick share `0.5 * dv * dt` to the position, so a drive-only tick advances exactly as the trapezoid
`p += 0.5 * (v0 + v1) * dt`. The kernel carries the split in the two integrator channels:

| Channel | Input | Position term |
|---|---|---|
| Drive | `SustainedImpulse` | `0.5 * (J / m) * dt` |
| Brake, slope gravity, external | `Impulse` | `(J / m) * dt` (the tick-start `v_after * dt`) |

The trapezoid start of the fixed step is the velocity after the instantaneous channel, so the drive is the only
channel that gains the half-tick term. Both channels are fixed point and allocate nothing.
`Tools/src/core/simulation/drivePreview.ts` uses the same trapezoid, so the kernel and the Studio replay agree tick
by tick over a one-shot; a steady loop delivers a zero net drive over its cycle, so its cycle displacement is
unchanged.

## 3. The drive-row counter

The plant record is a working-layer structure; it is not a field of `CanonicalState`, and the 48-byte state layout does
not change.

| Field | Unit | Initial value |
|---|---|---|
| `PlantId` | id | The next id at the first loaded tick; monotonic, starting at 1 |
| `ContactIndex` | index | The active contact index from the committed directive |
| `LimbClock` | tick | 0 at the first loaded tick, one more each loaded tick |
| `OnsetTicks` | tick | The blended row onset, sampled at the first loaded tick |
| `EnableTick` | tick | The first tick whose limb clock reaches the onset |
| `ReleaseTick` | tick | The exclusive end of the delivery window, from the directive or the stance fallback |
| `AuthoredNet` | 1/65536 kg m/s, per axis | The blended `G(1) * impulse`, sampled at the enable tick |
| `Remaining` | 1/65536 kg m/s, per axis | `AuthoredNet` at the enable tick; the undelivered vector |
| `Delivered` | 1/65536 kg m/s, per axis | 0; accumulated signed each tick |
| `CurveSamples` | Q16 signed, fixed count | The blended cumulative `G` sampled at the enable tick |
| `RowRefs` / `RowWeights` | row indices and Q16 | The captured active rows and weights, sampled at the first loaded tick |

The counter advances with the normalized coordinate and the gross curve increment:

```text
u_k     = clamp((tick - enable) / max(release_tick - enable, 1), 0, 1)
gross   = AuthoredNet / G(1)                       per axis
J_tick  = round(gross * (G(u_(k+1)) - G(u_k)))     signed quanta, per axis
Remaining -= J_tick
Delivered += J_tick
```

`release_tick` is the exclusive end of the window. The directive resolves one absolute release tick per limb from the
applied plan first; without a plan the resolved row's stance ticks supply it. The last tick of the window delivers
`Remaining`, so the counter ends at exactly zero and the sum is the authored net.

`J_tick` is signed: a row delivers negative quanta over its reverse lobe, so `Remaining` rises above `AuthoredNet`
and returns to zero. A curve that reaches the net before the release tick keeps delivering its tail; the net counter
is a report, not a delivery switch. The counter never loses or gains a quantum beyond the per-tick rounding, which
the last tick absorbs. `Transmission` is the delivered net projected on the authored net, over the authored net.

The curve is stored as a fixed number of cumulative samples, not as a formula. The bake resamples the authored shape at
`s = i / 16` for `i = 0..16`; the kernel interpolates linearly between samples. The last tick uses the remainder, so
sampling does not drift.

## 4. The energy ledger

Every body channel books work in quanta of 1/1024 J. The rows are:

| Row | Sign |
|---|---|
| `ActuatorWorkIn` | `>= 0` |
| `GravityWork` | signed |
| `ContactWork` | signed |
| `BrakeWork` | `<= 0` |
| `FrictionDissipation` | `>= 0` |
| `ContactImpactLoss` | `>= 0` |
| `ForcedWork` | signed |
| `DampingWork` | `<= 0` |
| `RegenStored`, `RegenWorkIn` | `>= 0`; separate sources, not in the body closure |
| `LiftWork`, `LiftActuatorBudget` | `>= 0`; separate height-plan rows, not in the body closure |

The body closure is:

```text
delta_K = ActuatorWorkIn + GravityWork + ContactWork + BrakeWork + ForcedWork + DampingWork
          - FrictionDissipation - ContactImpactLoss
```

The kernel books the rows in channel order (brake, drive, friction, gravity, forced, damping, collision), so the closure
is exact by construction. It quantizes each row once. The integer residual is bounded by one quantum per booked body
row plus one; a larger residual sets `ClosureMismatch`. The cone clip is reported as `ClippedWork`, a diagnostic; it
is never booked as friction.

## 5. Error bounds

For one quantization step, `|epsilon| <= q/2` and `sigma = q / sqrt(12)`.

| Source | Bound |
|---|---|
| Speed worst-case bias, 600 ticks | 1.526e-4 m/s |
| Speed random walk, 600 ticks | 1.0789e-4 m/s |
| Direction worst-case, 10 s at 6 m/s | 1.585e-3 m |
| Position quantization | `<= q_p / 2 = 1.2207e-4 m` |
| Quantum dead zone, 60 Hz | 0.0146484375 m/s |

These are assertions on the quanta, not measured production error.

## 6. Update rates

| Concept | Role | Value |
|---|---|---|
| Physics rate `StepsPerSecond` | Integration step `dt = 1/P` | Default 60 Hz; at least 1 |
| Submission rate `TicksPerSecond` | State sampling and network tick | 20, 60, 64, or 128 tps; default 60 |

```text
steps(k) = floor((k + 1) * P / T) - floor(k * P / T)
```

After `N` ticks the physics step count is `floor(N * P / T)`. The step count is determined by `(P, T, k)`; the schedule
carries no hidden history.

## 7. Determinism

| Path | Guarantee |
|---|---|
| Fixed point | Integer state arithmetic; bitwise equality across supported platforms |
| Quantized interfaces | Snapshots, hashes, rollback, and messages are byte-comparable |
| Drive rows | Integer row counter with a rounded share; bitwise per plant once the enable tick and the curve samples match |
| Directive | Integer animation IDs, Q16 weights, and contact indices; recorded in replay |
| PCMF | Replay-deterministic by decision record, not bitwise across platforms |

The authoritative drive path is fixed-point. The PCMF uses floating softmax, iteration, and pose, so its replay records
the decision set: active animation IDs and weights, contact indices, applied and proposed directive ids, plan validity,
`FieldEpoch`, `SkeletonId`, contact holes, prediction debt, display-root residual, and the energy ledger. The PCMF never
writes canonical state, so its float path cannot change the body except through the committed directive.

## 8. Contact load

The load model is quasi-static and vertical: no CoM offset, inertia tensor, pitch, roll, or contact torque.
`ContactCount` is the number of loaded sole points and `C_limb` the number of loaded limbs.

```text
N_l = m g cos(theta_l) / C_limb
f_l = N_l n_l + t_l
p_CoP = sum_l (f_l^z / (m g)) p_l
dist(p_CoP, P) / r_in <= CoPResidualTol

minimize   sum_l [ w_n (N_l - N_l^0)^2 + w_t ||t_l||^2 ]
subject to sum_l (N_l n_l + t_l)_z = m g
           p_CoP = sum_l ((N_l n_l + t_l)_z / m g) p_l,  p_CoP in P
           N_l >= 0
           ||t_l|| <= mu_s,l N_l      (sticking)
           t_l = -mu_l N_l s_hat_l    (sliding)
```

`N_l^0` is the analytic warm start; `w_n` and `w_t` weight the normal and tangential terms. The CoP constraint is
linear because `p_l` is fixed and the total vertical force is `m g`. One or two loaded limbs with a common normal use
the analytic share and the CoP test; three or more limbs, a normal spread above `NormalDeviationTol`, or a CoP outside
the polygon require the QP. An infeasible or non-converged solve reports `EquilibriumInfeasible`, holds confirmed
support, and produces no propulsion; replan after `K_infeasible`. `LoadShare = f_l^z / (m g)` sums to one and is a
contract field; loaded limbs are ordered by `ContactPointId`, then `LimbId`.

## Related documents

- [Drive model](../Architecture/DriveModel.md): the equations and the order.
- [Drive numbers](../Architecture/DriveNumbers.md): derivations and gates.
- [Kernel](../Architecture/Kernel.md): the contact solve and the load.
- [Locomotion profile](LocomotionProfile.md): the authored values.
