# Drive numbers

The derivations, worked tables, and conformance gates behind the drive model. This page turns the equations in
[Drive model](DriveModel.md) into checkable numbers. A gate without a fixture is not passed.

## 1. Units and quanta

| Quantity | Quantum | Type |
|---|---|---|
| Position | 1/4096 m | `Math::PositionScalar` |
| Speed | 1/65536 m/s | `Math::SpeedScalar` |
| Direction axis | Q0.15 | `Math::DirectionAxisScalar` |
| Yaw rate and angle | 1/65536 rad/s and rad | `Math::YawRateScalar`, `Math::AngleScalar` |
| Mass | 1 g | `Math::MassScalar` |
| Impulse | 1/65536 kg m/s | `Math::ImpulseScalar` |
| Work | 1/1024 J | `Physics::WorkScalar` |
| Normal force | 1/1024 N | `Contacts::ForceFractionBits = 10` |
| Working position | 1/2^24 m | `Math::WorkingPositionScalar` |

## 2. Row net and the steady loop

For one row:

```text
J_net = G(1) * impulse
```

A loop is a sequence of plants that repeats. Its cycle net is the vector sum:

```text
J_cycle = sum_rows G_row(1) * impulse_row * u_row
```

A steady loop on level ground has `J_cycle = 0`. Its cycle map is then `v -> v`: the loop is neutral in speed and
repeats the speed profile inside the cycle. A nonzero cycle net drifts the body by `J_cycle / m` per cycle.

On a slope the loop must also cancel the gravity impulse:

```text
J_cycle + m * g * sin(theta) * T_cycle = 0      up-slope
```

A descending body that does not cancel the impulse accelerates until the rows or the input remove it; the model has no
terminal speed.

## 3. A shaped row, tick by tick

`impulse = 100 N s`, `shape = [-0.20, 0.05, 0.50, 0.80]`, 10 ticks. The positive increments are `0.25`, `0.45`, and
`0.30`, so the samples are already normalized. The last sample is the net share, `0.80`, and the net is `80 N s`.
`J_tick` is the signed increment; the remaining column starts at the net, rises during the reverse lobe, and ends at
zero:

| Tick | `u` | `G(u)` | `delta G` | `J_tick` | remaining |
|---|---|---|---|---|---|
| 1 | 0.0--0.1 | -0.08 | -0.08 | -8.00 | 88.00 |
| 2 | 0.1--0.2 | -0.16 | -0.08 | -8.00 | 96.00 |
| 3 | 0.2--0.3 | -0.15 | 0.01 | 1.00 | 95.00 |
| 4 | 0.3--0.4 | -0.05 | 0.10 | 10.00 | 85.00 |
| 5 | 0.4--0.5 | 0.05 | 0.10 | 10.00 | 75.00 |
| 6 | 0.5--0.6 | 0.23 | 0.18 | 18.00 | 57.00 |
| 7 | 0.6--0.7 | 0.41 | 0.18 | 18.00 | 39.00 |
| 8 | 0.7--0.8 | 0.56 | 0.15 | 15.00 | 24.00 |
| 9 | 0.8--0.9 | 0.68 | 0.12 | 12.00 | 12.00 |
| 10 | 0.9--1.0 | 0.80 | 0.12 | 12.00 | 0.00 |

The signed sum is `-15 + 95 = 80`. The last tick takes the whole remainder, so the partition is exact in real
arithmetic and the counter loses nothing to rounding.

The peak force of the row is the largest tick share over the mean share times the net impulse over the window. For the
table above the peak is `0.18 / 0.08 = 2.25` times the mean; in force terms, `peak_share * impulse / dt`.

## 4. The transition brake

The brake is one medium gravity. With `a_b = 9.81 m/s^2`:

```text
stop time       v / a_b
stop distance   v^2 / (2 a_b)
```

From 8 m/s: `8 / 9.81 = 0.815 s` over `8^2 / (2 * 9.81) = 3.26 m`.

The share of kinetic energy removed per 100 ms at a rounded 10 m/s^2 (a 1.019 g reference) is:

| Speed before the step | Drop | Energy share removed |
|---|---|---|
| 8 m/s | 1 m/s | 23.4 % |
| 7 m/s | 1 m/s | 26.5 % |
| 6 m/s | 1 m/s | 30.6 % |
| 5 m/s | 1 m/s | 36.0 % |
| 4 m/s | 1 m/s | 43.8 % |
| 3 m/s | 1 m/s | 55.6 % |
| 2 m/s | 1 m/s | 75.0 % |
| 1 m/s | 1 m/s | 100 % |

At exactly 1 g the drop is `0.981 m/s` per 100 ms. The table is the rounded 10 m/s^2 reference, not the kernel value.

The brake is distributed by normal load and capped at `m|v|`. With two plants of equal load and a demand of
`min(|v|, a_b dt)`, each serves half; the sum is the demand. With eight plants the same rule holds; no plant can serve
more than its load share, and the sum cannot exceed the stopping impulse.

## 5. Actuator work (accounting only)

The drive delivers the authored impulse in full; no power value limits it. The support channel has a separate per-limb peak-power cap. The ledger still measures the work of a
tick:

```text
W_tick = J_tick . v + |J_tick|^2 / (2 m)
```

Over a plant the drive draws:

```text
W = J_net . v + J_peak^2 / (2 m N)
```

with `N` the tick count of the window. A row with a reverse lobe has almost no net work, but its forward lobe still
draws peak work. The numbers below are measurements of the authored rows, not limits: no budget is derived from them.

| Row | `impulse` | `v` | Work per plant | Window | Average power |
|---|---|---|---|---|---|
| walk | 157 N s | 1.5 m/s | 240 J | 0.54 s | 445 W |
| jog | 389 N s | 4.0 m/s | 1591 J | 0.45 s | 3536 W |

The two speeds are the operating speeds of the animations, not a model constant.

## 6. Cadence headroom

```text
phase rate = speed / stride          clamped at cadence_max
speed cap  = stride * cadence_max
```

A row whose operating speed exceeds the cap plays under a phase clamp; the report carries `CadenceClamped`. The cap is
a property of the clip set, not a taste.

## 7. Friction demand and the load check

The row's `friction` is the minimum static coefficient the drive envelope needs on the plant load:

```text
friction = max( maxFrictionRequiredGrounded, max_k |J_drive(k)| / (0.98 * N_k) )
```

`N_k` is the plant's actual normal load from the contact budget; `0.98` is the 2% load margin. The runtime cone uses
the project material's `mu_s` and `mu_k`; a demand above the material reports `GripDemand`. The load check warns
before the run; it does not reject the row.

For a single loaded point on flat ground:

```text
N_k = m g cos(theta_k) * s_k        sum_k s_k = 1
capacity = mu * N_k
stand / slide test: tan(theta) <= mu
```

## 8. Conformance gates

| Gate | Check |
|---|---|
| G1 loop balance | A level loop's cycle net is zero within one impulse quantum |
| G2 net total | A plant's delivered net equals the authored net, or `ImpulseShort` reports the remainder |
| G3 mass scaling | The same impulse on a different mass gives `delta v = J / m` within one speed quantum |
| G4 friction monotonicity | Lowering the material `mu` never increases the delivered tangential impulse |
| G5 window independence | A window change with no contact loss delivers the same net within one quantum |
| G6 onset | No drive before the enable tick; a plant that closes early reports `WindupMiss` |
| G7 release | No drive at or after the release tick; the transition brake owns the stop |
| G8 determinism | The fixed-point drive step produces the same state hash across the supported tick rates and platforms |
| G9 no setpoint | A source scan finds no target-speed field or speed servo in the kernel |
| G10 phase rate | `speed / stride` clamped by `cadence_max`; `CadenceClamped` when the cap is reached |
| G11 transition brake | From 8 m/s the brake stops in `0.815 s` over `3.26 m` at 1 g |
| G12 energy closure | The integer ledger closes within its documented quantum residual on every gate scenario |
| G13 multi-plant brake | Two to eight loaded plants never reverse the body and never raise its kinetic energy |
| G14 input rate independence | The same stick produces the same `InputSnapshot` at one, four, and eight samples per tick |
| G15 selection determinism | The same active animation IDs and Q16 weights produce the same `ResolvedRow` and the same plant |

G1-G10 are the original drive gates; G11-G15 cover the transition brake, the ledger, the multi-plant brake, the input
merge, and the per-animation selection. A gate passes only with a named CTest fixture and a recorded result.

Core fixtures in `CBLDriveCoreTests`:

| Gate | Fixture |
|---|---|
| G1 | `DriveConformance.G1LoopBalance` |
| G2 | `DriveConformance.G2NetTotalAndImpulseShort` |
| G3 | `DriveConformance.G3MassScaling` |
| G4 | `DriveConformance.G4FrictionMonotonicity` |
| G5 | `DriveConformance.G5WindowIndependence` |
| G6 | `DriveConformance.G6Onset` |
| G7 | `DriveConformance.G7Release` |
| G8 | `DriveConformance.G8Determinism` |
| G11 | `DriveConformance.G11BrakeStopsAtOneG` |
| G12 | `DriveConformance.G12EnergyClosure` |
| G13 | `DriveConformance.G13MultiPlantBrake` |
| G15 | `DriveConformance.G15SelectionDeterminism` |

G9 is a source scan, G10 is the PCMF phase clamp, and G14 is the input merge; they are not drive-core fixtures.

## Related documents

- [Drive model](DriveModel.md): the equations and the order.
- [Locomotion profile](../Reference/LocomotionProfile.md): the authored values.
- [Project config](../Reference/ProjectConfig.md): stance, stride, cadence, contact indices.
- [Numeric model](../Reference/NumericModel.md): quanta and error bounds.
- [Testing](../Testing/README.md): how the gates run.
