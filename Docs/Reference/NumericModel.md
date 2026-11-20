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

The position and root state are signed 20-bit fixed-point values with 12 fractional bits: quantum `1/4096 m`, range `[-128, 128) m`. This range is sufficient for scene-scale travel and for the 45 mm slip gate (`45 mm = 184` quanta). Contract-v2 transport uses the same 20.12 statement; it does not use a separate `12.4` layout.

`BudgetPoint::NormalForceRaw` is a quantized contract/replay view at 1/1024 N. The solver uses the unquantized `ComputeNormalLoadNewtons` value so that rounding does not accumulate into speed drift. The PCMF receives the quantized field; its floating math does not inherit the kernel bitwise guarantee.

## Representation layers

| Layer | Representation | Purpose |
|---|---|---|
| Working layer | `WorkingState` / `FixedWorkingState` | Per-step computation with error-feedback residuals |
| State layer | `CanonicalState` (48-byte fixed-point) | Authoritative displacement, snapshots, rollback, network, hashing |
| Exchange layer | Explicit field order, little-endian 48 bytes | Replay frames, messages, golden vectors |

## Determinism scope

The kernel fixed-point path is bitwise on supported platforms. The PCMF uses floating softmax/iterations/pose and is **replay-deterministic by decision record**, not bitwise cross-platform. Replay includes top-k/order, quantized weights/phase, LOD/mode, applied/proposed plan ids and validity, `FieldEpoch`, `SkeletonId`, contact holes, prediction debt, display-root residual, and the energy ledger. See [Contract v2](../Architecture/ContractV2.md) and [Claim boundary](../Architecture/ClaimBoundary.md).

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

The per-tick active budget is:

```text
B_pos = max(0, P_act) * dt,    B_pos >= 0
```

`B_pos` is the maximum **positive** mechanical work the active and contact solve may add in one tick. It is not a cap on `|delta_E|`, and it does not limit braking. Negative work removes energy and consumes no positive budget. A negative `P_act` is invalid and yields `B_pos = 0`; non-finite input is rejected.

Define:

```text
L = J . v
Q = |J|^2 / (2m)
delta_E = L + Q
```

The projection is:

1. Reject non-finite input and `dt <= 0`; a negative `P_act` sets `B_pos = 0` and is flagged. A non-finite or invalid step is a fail-closed no-op.
2. A negative-work impulse (`L < 0`) is a brake or a dissipative contact impulse. It is bounded by brake authority `J_brake_max`, or by the friction cone for contact friction, and by the stopping impulse. `J_brake_max = min(J_brake_grant, J_traction)`, where `J_traction` is the friction/traction capacity of the confirmed support set over the tick. It is **not** zeroed because kinetic energy exceeds `B_pos`.
3. If `delta_E <= B_pos`, pass the impulse unchanged, including all negative `delta_E`.
4. Otherwise scale the impulse by `alpha * J`, with

```text
alpha = (-L + sqrt(L^2 + 4 * Q * B_pos)) / (2 * Q)
```

Clamp `alpha` to `[0, 1]`. For `B_pos = 0` this scales an over-strong brake to net-zero work rather than rejecting it.

Projection order is brake, then turn, then accelerate. Braking spends no positive budget; the remaining `B_pos` bounds the turn and acceleration components. A brake never adds positive work beyond `B_pos`.

## Dissipation and regeneration

Dissipative losses and actuator braking are separate:

- `FrictionDissipation` and `ContactImpactLoss` are always dissipative. Friction sliding and contact impact never feed regeneration.
- `BrakeWork` is negative mechanical work by the brake actuator. Only `BrakeWork` may feed `RegenStored`.

```text
E_brake   = max(0, -BrakeWork)
E_regen   = min(E_brake, E_regen_cap)
E_diss    = E_brake - E_regen + FrictionDissipation + ContactImpactLoss
```

`E_regen_cap` is the smaller of the per-tick cap and the remaining per-plant cap from the morphology profile. `RegenStored` is accounting only; it is not automatically returned to the body. A `RegenGrant` may release `E_out <= eta * E_regen` with efficiency `eta <= 1` into a separate `RegenWorkIn` source. It does **not** enter `ActuatorWorkIn` and does not increase `B_pos` unless a grant explicitly converts it; it never funds braking. `RegenClipped` is set when the cap clips.

## Energy ledger

| Field | Sign and meaning |
|---|---|
| `ActuatorWorkIn` | `>= 0`; positive work admitted under `B_pos`, excluding regen |
| `GravityWork` | Signed work from gravity/medium feed-forward |
| `ContactWork` | Signed work from contact/friction impulses |
| `BrakeWork` | `<= 0`; actuator brake work only |
| `FrictionDissipation` | `>= 0`; friction/slide loss, never regenerated |
| `ContactImpactLoss` | `>= 0`; contact-impact loss, never regenerated |
| `RegenStored` | `>= 0`; `BrakeWork` part retained under `E_regen_cap` |
| `RegenWorkIn` | `>= 0`; granted regen released under `E_out <= eta E_regen` |
| `RegenGrant` | Authorization/efficiency record for a regen release; not an energy source by itself |
| `Dissipated` | `>= 0`; brake loss not regenerated plus friction/impact loss |
| `LiftWork` | `>= 0`; booked `m g delta_h` from the height plan |
| `LiftActuatorBudget` | `>= 0`; per-tick and cumulative lift budget |
| `PredictionDebtImpulse` | Signed impulse debt, `kg*m/s`, bounded |
| `Flags` | `RegenClipped`, `BudgetClipped`, `InvalidInput`, `BrakeAuthorityLimited`, `DebtUnrepaid` |

Closure is checked within one quantum. Braking does not make `E_body` increase, and kinetic energy never goes negative. `RegenWorkIn` is a separate source and is never counted as friction recovery.

## Prediction debt

Prediction debt is an impulse:

```text
D_{k+1} = clamp(D_k + J_pred - J_actual, -D_max, D_max)    [kg*m/s]
J_repay  = min(|D_k| / T_repay, J_repay_cap)               [kg*m/s per tick]
J_repay_cap = r_max * J_brake_max
```

`T_repay` defaults to 4 ticks; `D_max` is an impulse cap; `r_max` is dimensionless with default 0.25, so `J_repay_cap` is an impulse per tick derived from brake authority. At the cap, anti-windup reduces the predicted impulse cap, freezes phase warp, and sets `DebtSaturated`. If `B_pos = 0` and `D != 0`, the correction cannot add positive work: it is clipped/carried and flagged `DebtUnrepaid`; the debt is never repaid by hidden energy. A `B_pos=0, D!=0` test is required.

## Braking cases## Braking cases

- **High-speed quick-stop.** At high speed, `B_pos` is much smaller than the kinetic energy. A full-stop impulse has `L < 0` and `delta_E < 0`, so it passes the positive budget; it is limited only by `J_brake_max` and the stopping impulse. Multiple ticks are allowed when `J_brake_max` is smaller than the momentum.
- **Downhill braking.** Gravity adds positive work along the slope. The brake must remove at least that gain to hold speed. `GravityWork` and `BrakeWork` are separate ledger entries; a brake impulse that removes more than the current kinetic energy is clamped to the stopping impulse, and the residual brake authority is reported.
- **Brake plus propulsion.** A mixed request applies the brake component first, then charges the propulsive component against the remaining `B_pos`; the brake component cannot fund propulsion.

## Angular momentum and actuator ledgers

The angular ledger is separate from the energy ledger. Yaw is an accounted non-contact channel; contact torque is not modeled.

| Field | Sign and meaning |
|---|---|
| `YawImpulseIn` | Signed `tau_act * dt` admitted under turn authority |
| `ReactionImpulse` | Signed accounted reaction; the virtual sink/source for the yaw controller |
| `ContactTorqueImpulse` | Fixed zero in v2; kept explicit so a future model cannot add it silently |
| `YawMomentum` | Per-tick value and cumulative sum |
| `YawCap` | Per-tick and cumulative authority cap |

The closure is `delta_YawMomentum = YawImpulseIn + ReactionImpulse + ContactTorqueImpulse`, checked within one quantum. The reaction term is deliberately not claimed as a physical contact torque: the kernel yaw controller writes yaw under turn authority, and the ledger records where the reaction is accounted. The lift plan draws from `LiftActuatorBudget`; a missing or insufficient budget holds height instead of inventing lift. Friction/impact dissipation is accumulated in the energy ledger and is never negative. Acceptance checks yaw closure, cap compliance, lift-budget compliance, and monotone dissipation.

## Contact load

The load model is quasi-static and vertical. The body is upright and yaw-only; there is no CoM offset in the dynamics, no inertia tensor, no pitch/roll, and no free-body moment balance. `ContactCount` is the number of loaded sole points; `C_limb` is the number of loaded limbs. They are separate.

The QP variables are per loaded limb: `N_l` (normal) and `t_l` (tangential). Sole points supply `p_l`, contact frames, support polygons, and slip geometry; they are not independent QP variables.

| Condition | Model |
|---|---|
| `C_limb <= 2`, normal spread at most `NormalDeviationTol`, analytic CoP inside the polygon | Analytic load share |
| `C_limb >= 3`, normal spread above `NormalDeviationTol`, or analytic CoP outside the polygon | CoP/support-polygon QP; mandatory |
| QP infeasible or not converged within the cap | `EquilibriumInfeasible`; hold confirmed support, no propulsion, replan/fallback after `K_infeasible` ticks |

The analytic candidate is

```text
N_l = m g cos(theta_l) / C_limb
f_l = N_l n_l + t_l
p_CoP = sum_l (f_l^z / (m g)) p_l
```

For `C_limb = 1`, `N = m g cos(theta)` and the slope tangential is chosen within the cone; single support is always feasible and does not fail closed. The analytic CoP is accepted only if

```text
dist(p_CoP, P) / r_in <= CoPResidualTol
```

`P` is the convex hull of the loaded sole points projected on the support plane, `r_in` is its inradius, and `CoPResidualTol` defaults to 0.05 (5% of the inradius) with a 2 mm floor. This is a distance relative to the polygon, not a torque arm.

The QP is

```text
minimize    sum_l [ w_n (N_l - N_l^0)^2 + w_t ||t_l||^2 ]
subject to  sum_l (N_l n_l + t_l)_z = m g
            p_CoP = sum_l ((N_l n_l + t_l)_z / m g) p_l
            p_CoP in P
            N_l >= 0
            ||t_l|| <= mu_s,l N_l        (sticking)
            t_l = -mu_l N_l s_hat_l      (sliding)
```

`N_l^0` is the analytic/warm start. The CoP constraint is linear because `p_l` is fixed and total vertical force is `m g`. There is no moment constraint and no `L_ref` torque residual. Load shares are `s_l = f_l^z / (m g)`, sum to 1, and are contract fields. Only loaded limbs enter the active set, ordered by `ContactPointId` ascending and then `LimbId`; unloaded sole points are excluded.

A feasible distribution exists for a supported upright body with non-negative normal loads and a CoP in the support polygon. Infeasibility or non-convergence sets `EquilibriumInfeasible`, keeps confirmed support, produces no propulsion from unresolved contacts, and requests replan/fallback after `K_infeasible` ticks; it does not stall the whole character by default. Contact torque is not modeled.

## Units and dimensions## Units and dimensions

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
