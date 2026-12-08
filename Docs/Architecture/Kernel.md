# Kernel

The kernel is a fixed-point contact-impulse simulator for upright characters. It owns
horizontal position, horizontal velocity, contact load, the drive, the transition brake, the
friction cone, collision slide, accounted facing, and the energy ledger.

## State and quanta

| Quantity | Type | Quantum |
|---|---|---|
| Position | `Math::PositionScalar` | 1/4096 m |
| Speed | `Math::SpeedScalar` | 1/65536 m/s |
| Direction axis | Q0.15 | 1/32768 |
| Yaw rate, angle | `Math::YawRateScalar`, `Math::AngleScalar` | 1/65536 rad/s, rad |
| Mass | `Math::MassScalar` | 1 g |
| Impulse | `Math::ImpulseScalar` | 1/65536 kg m/s |
| Work | `Physics::WorkScalar` | 1/1024 J |
| Working position | `Physics::FixedWorkingState` | 1/2^24 m |

The canonical state is value-semantic. The fixed working layer carries extra precision between
quantizations. `Physics::FixedStep` and `Drive::StepDrive` are pure functions of their inputs.

## Contact budget

A sole point counts only when it is support-capable, its normal faces the reference up axis,
and its gate is open. Membership is confirmed over two frames. Each point carries a share of
body weight along its normal:

```text
N_k = m g cos(theta_k) * s_k        sum_k s_k = 1
```

One or two loaded limbs with a common normal use the analytic share when the center of pressure
lies inside the support polygon. Three or more limbs, mixed normals, or a center outside the
polygon use the per-limb center-of-pressure solve. Single support is always feasible. An
infeasible distribution holds confirmed support, produces no propulsion, and reports
`EquilibriumInfeasible`.

## Friction cone

The transition brake, the ground-strength support, and the authored drive share one cone per
plant:

```text
cap = mu_s * N_i * dt       sticking
cap = mu_k * N_i * dt       sliding
1  clip the brake share to cap
2  scale support and drive by the largest lambda in [0, 1] with
   |J_brake + lambda * (J_support + J_drive)| <= cap
3  report (1 - lambda) * (J_support + J_drive) as FrictionClip
```

A clipped impulse never reaches the body and is not booked as dissipation. The kernel reports
it as `ClippedWork`.

## Drive step

`Drive::StepDrive` runs the ordered drive pipeline:

```text
1  validate the bank header and the committed directive
2  resolve the active rows into one ResolvedRow per limb
3  advance the plants and sample the signed curve
4  compute the transition brake and distribute it by normal load
5  compute the strength-limited up-slope support
6  run the cone on the brake, support, and drive resultant
7  add slope gravity and the forced impulse
8  integrate horizontally with the fixed working layer
9  advance facing and book the energy ledger
```

The drive is a sustained impulse: velocity takes `dv = J/m` and position takes the trapezoid
share `0.5 * dv * dt`. The brake and an external impulse are tick-start impulses. Slope gravity
uses the sustained channel so it cancels support without a downhill half-tick bias.

## Transition brake

The brake removes speed at one medium gravity, only while a contact is loaded, in two cases:

```text
no input                  drop = min(|v|, a_b * dt) opposite v
intent direction change   r    = u_old - (u_old . u_new) u_new
                          drop = min(|v . r_hat|, w * a_b * dt)
```

It is distributed by normal load, capped at `m|v|`, served before the drive in the same cone,
booked to `ContactWork`, and never regenerates.

## Collision and facing

`Contacts::Slide` is a collide-and-slide loop over host sweeps: send a sweep, take the hit,
remove the normal component, project the tangent, and repeat up to eight times. A step hit lifts
along the up axis and retries once. The kernel never passes silently through geometry.

Facing is an accounted channel: `dL = tau dt`, capped by `YawCap`. It never changes speed. A
change of travel direction comes from the row impulse inside the cone; the retired component is
removed by the transition brake.

## Height and display

Vertical height is not a contact-impulse channel. The host supplies a support plane and a landing
target. The kernel's height plan books lift work `m g delta_h`; the pure-physics host integrates
a ballistic arc while no support is held. The display root is a render-only residual and cannot
write canonical state.

## Energy ledger

Rows are booked in channel order so the closure is exact by construction:

```text
delta_K = ActuatorWorkIn + GravityWork + ContactWork + BrakeWork + ForcedWork + DampingWork
          - FrictionDissipation - ContactImpactLoss
```

The ledger closes within one work quantum per booked body row. The closure check sets
`ClosureMismatch` when the integer residual exceeds that bound. The ledger measures; it never
limits an authored row. Only the cone and slope gravity limit the drive.

## Invariants

| # | Invariant |
|---|---|
| K1 | The same input sequence and committed directives produce the same state |
| K2 | State has value semantics; the step is a pure function |
| K3 | The tick rate is fixed; submission and render rates are independent |
| K4 | The friction angle decides whether the character stands or slides |
| K5 | The kernel link closure is CNL and xxHash only |
| K6 | No kernel path reads a speed setpoint |
| K7 | The authored impulse is delivered in full, or the shortfall is reported |
| K8 | The energy ledger closes within its documented bound |

## Source map

| Path | Content |
|---|---|
| `Cbl/Core/Physics` | Canonical state, fixed working state, integrators, medium |
| `Cbl/Core/Contacts` | Budget, load, cone, support, slide, snapshots, peer coupling |
| `Cbl/Core/Drive` | Bank, directive, rows, plants, curve, brake, step, energy |
| `Cbl/Core/Locomotion` | Authority, facing, forced momentum, input merge |
| `Cbl/Core/Time` | Tick configuration and schedules |
| `Cbl/Core/Replay` | State hash and replay frame |
| `Cbl/Math` | Quanta, quantization, fixed math, POD checks |
| `Cbl/Coupling` | Motion contract, scheduler, prediction, correction |
