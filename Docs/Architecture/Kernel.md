# Kernel

What the kernel owns inside one tick: the grants that open a channel, the contact that carries an impulse, the load and
friction that cap it, the drive and brake that spend it, and the displacement, facing, and energy it writes.

## Authority arbitration

A grant states what an act may attempt, not what the body does. It carries `ActId`, `Priority`, `VMaxRaw`
(1/65536 m/s), `LinearOwner`, `AngularOwner`, `Accumulate`, `GateMask`, `PhaseMask`, and an optional
`LocomotionTimeline` at 1/2^20 s.

Arbitration is deterministic: priority descending, then `ActId` ascending, one pass into a fixed-capacity buffer.
Duplicate act ids and duplicate linear or angular owners are conflicts and are reported. A channel opens when the
contact-kind mask and the phase mask both allow it. `VMaxRaw` caps the channel rather than naming a speed. The transition brake needs no grant
because it belongs to a contact that already exists.

## Contact budget and load

A sole point counts only if it is support-capable, its normal faces the reference `+Z` up axis, and its gate is open;
membership is confirmed over two frames, so a one-frame flicker cannot flip the count. Each point carries a share of
body weight along its own normal:

```text
N_k = m g cos(theta_k) * s_k        sum_k s_k = 1
N_l = m g cos(theta_l) / C_limb     analytic share
```

`theta_k` is the angle between the point normal and the reference `+Z` up axis, and the per-point capacity `mu_k N_k` gives
the stand-or-slide test `tan(theta) <= mu`. One or two loaded limbs with a common normal take the analytic share,
accepted only if its CoP lies inside the support polygon:

```text
p_CoP = sum_l (f_l^z / (m g)) p_l,  f_l = N_l n_l + t_l
dist(p_CoP, P) / r_in <= CoPResidualTol
```

`P` is the convex hull of the loaded sole points on the support plane, `r_in` its inradius, and `CoPResidualTol`
defaults to 0.05 with a 2 mm floor: a distance relative to the polygon, not a torque arm. Three or more loaded limbs,
normals beyond `NormalDeviationTol`, or a CoP outside the polygon take the per-limb CoP QP, which has no moment
equation; [Numeric model](../Reference/NumericModel.md) holds its constraint set and weights.

Loaded limbs enter in `ContactPointId` order, then `LimbId`. Single support is always feasible; with no feasible
distribution the kernel keeps confirmed support, produces no propulsion from unresolved contacts, reports
`EquilibriumInfeasible`, and requests a replan after `K_infeasible`. `LoadShare` and `CoP` are contract fields,
validated inside the polygon.

## The friction cone

The transition brake, the ground-strength support, and the drive act on the same loaded contacts, so they consume one
friction budget. The cone runs once per plant on their resultant, and the brake is served first:

```text
cap = mu_s * N_i * dt          sticking
cap = mu_k * N_i * dt          sliding
1  the brake share is clipped to cap
2  the support and drive are scaled by the largest lambda in [0,1] with
   |J_brake + lambda * (J_support + J_drive)| <= cap
3  (1 - lambda) * (J_support + J_drive) is reported as FrictionClip and never reaches the body
```

Static friction does no work; it transmits the push. A sliding point delivers at the kinetic cap, dissipates the sliding
work into `FrictionDissipation`, and records slip on the plant's anchor. Stick returns only at zero slip with the
demand back inside the static cone, with hysteresis.

## Impulse delivery and the energy ledger

The drive delivers the authored signed impulse in full. The only limits on a row are the friction cone and the slope
gravity; the automatic ground-strength support is additionally limited by each limb's `max_force`, `force_rise`,
`peak_power` at the current speed, the row-force headroom, and the same cone. No actuator power budget exists for the
authored drive, so no power or energy value scales, clips, or gates a row impulse. A non-finite input fails closed.

The positive lobe's work books `ActuatorWorkIn`. The ledger measures; it never limits.

The ledger separates `ActuatorWorkIn` (`>= 0`), `GravityWork` and `ContactWork` (signed), `BrakeWork` (`<= 0`),
`FrictionDissipation` and `ContactImpactLoss` (`>= 0`), `ForcedWork` (signed), and `DampingWork` (`<= 0`).
`RegenStored`, `RegenWorkIn`, `LiftWork`, and `LiftActuatorBudget` are separate sources and do not enter the body
closure. The kernel books the rows in channel order, checks the closure every tick, and sets `ClosureMismatch` when the
integer residual exceeds its bound. The cone clip is a `ClippedWork` diagnostic, not a dissipation row.

The transition brake books `ContactWork` and never regenerates; it does not feed `RegenStored`. Only an explicit
actuator brake may do that.

## Displacement and collision

`Slide` is a state machine over host sweeps: send a sweep, take the hit, remove the normal component, project the
tangent, sweep the remainder, at most eight times. A step hit lifts along the up axis, retries once, then probes down
onto the measured top surface. At the iteration limit, on a degenerate normal, or on a penetration the remaining
displacement is clipped into the slide ledger; the kernel never passes silently through geometry.

The host sweep classifies a standable surface (`MaxSlopeCos`) and a low obstacle within `MaxStepHeight` as ground, then
probes down once to place the body proxy on its support.

## Accounted height and facing

| Channel | Writer | Accounting | Failure |
|---|---|---|---|
| Height | Support-height plan | `LiftWork = m g delta_h` under `LiftActuatorBudget`; normal velocity absorbed | No support holds the height; no ballistic fall |
| Facing and yaw | Turn channel | `dL = tau dt` into `YawImpulseIn`, capped by `YawCap` | Cap clip; `TurnSlip` diagnostic |

Both are accounted channels, not contact physics. A height change is booked as lift work, so there is no free
potential-energy change, and the facing channel never writes velocity: travel direction changes through the row's
impulse inside the cone, and the transition brake removes the retired component.

## Host trust and evidence

The host supplies geometry, support, surface velocity, and load evidence. The kernel validates it inside an envelope of
8 limbs, 4 sole points per limb, a bounded probe count, and the morphology profile's reach and footprint limits.

| Evidence | Required check |
|---|---|
| Contact point, normal, frame | Finite, unit normal, plane and frame id in range, point inside the declared footprint and the limb's reach envelope, footprint at least `MinSupportArea` |
| Surface velocity | Finite, within `MaxSurfaceSpeed`, consistent with the probe id |
| Load, CoP, identity | Shares non-negative and summing to one within one quantum, CoP inside the polygon, probe id and snapshot hash matching the query |

The kernel validates evidence and does not reconstruct physics from it: a rejected set keeps the last confirmed
support, produces no propulsion from the rejected contact, and sets a quality flag.

## Guarantees

| # | Guarantee | Evidence |
|---|---|---|
| K1 | The same input sequence and the same committed directives produce the same state sequence | Replay, golden vectors, tick-rate matrix |
| K2 | State has value semantics; the step is a pure function | Static checks, rollback tests |
| K3 | The physics update rate is constant; submission and render rates are independent | `StepSchedule` |
| K4 | The friction angle decides whether the character stands or slides | Budget capacity and slope acceptance |
| K5 | The kernel link closure contains CNL and xxHash | Configure-time dependency check |
| K6 | State layout and the C ABI are fixed by the build | POD assertions, C ABI tests |
| K7 | The fixed-point drive path is bitwise; the PCMF is replay-deterministic by decision record | Golden vectors, replay |
| K8 | Multi-limb load uses the CoP QP; single support is always feasible; infeasibility holds support | `ContactEquilibrium` tests |
| K9 | The authored impulse is delivered in full; only the cone and slope gravity limit it. The automatic support force is strength- and cone-limited | Energy gate, support tests |
| K10 | No kernel path reads a speed setpoint; every velocity change comes from an impulse | Source scan gate G9 |
| K11 | Tick N runs only the directive committed at the end of N-1 | Directive slot and replay |
| K12 | The energy ledger closes within its documented quantum residual | Energy gate G12 |

## Coupling interface

The boundary is one `MotionQuery` / `MotionReport` pair in `Cbl/Coupling/Contract.h`. The query carries the body
state, the contact load, the committed `DriveDirective`, the plant record, support, and the proposed next directive.
The report carries the pose, phase, anchors, the per-limb force echo, and the proposed directive for N+1.

The kernel consumes a committed directive and no predicted value. The coupling validates the directive, commits it at
the tick boundary, predicts the report, and corrects the pose; it writes no canonical state and no pose. See
[Motion contract](Contract.md) and [Coupling](Coupling.md).

## Related documents

- [Drive model](DriveModel.md), [Drive numbers](DriveNumbers.md): the drive, the brake, the cone, and the gates.
- [Numeric model](../Reference/NumericModel.md): quanta and the energy ledger.
- [Frame pipeline](FramePipeline.md): the full tick.
- [Claim boundary](ClaimBoundary.md): the physical and accounted channels.
- [Kernel architecture](../Reference/KernelArchitecture.md): modules and dependencies.
