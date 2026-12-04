# Claim boundary

This page separates the channels CBL claims as contact-impulse physics from the channels it accounts for, and names the
writer, the budget, and the fallback for each. It is a model boundary, not a build status.

## Model boundary

The body model is upright, yaw-only, and quasi-static for load. The dynamics have no CoM offset, no inertia tensor beyond
the scalar yaw inertia, no pitch or roll, no falling or recovery, and no contact torque. "Physical" applies only to the
horizontal and contact channels: position and horizontal velocity come from contact impulses. Height is an accounted
support-height plan, yaw is an accounted turn channel, collision slide is accounted, and display motion is a bounded
residual.

Balance is a load-distribution and support-polygon result, not a rigid-body dynamics result. The load solve distributes
vertical force over the loaded limbs and keeps the CoP inside the support polygon; it has no free-body moment equation.
Ballistic flight, jump, fall, and landing impulse are out of scope.

## Physical channels

| Channel | Writer | Actuator | Accounting | Failure |
|---|---|---|---|---|
| Horizontal X/Y displacement | Kernel | The signed row impulse along the row's character-space vector, after the load solve and one friction cone; the body-level transition brake served first; slope gravity; external impulse | Momentum and energy ledgers; `Transmission`, `FrictionClip`, `TransitionBrake` | No confirmed plant gives no drive; every clip is reported |
| Horizontal velocity | Kernel | The same impulse path, with trapezoid integration | Quantized state; energy ledger | Saturation and slip are reported |
| Contact and support state | Kernel | Host probe confirmed into a plant; per-limb normal load and friction capacity; CoP QP | Contact budget; static and kinetic cone; `EquilibriumInfeasible` on an infeasible load | Hold confirmed support, no drive from unresolved contacts, replan; no invented contact |

The designer authors the row in the [locomotion profile](../Reference/LocomotionProfile.md): per animation, per contact
part, per contact segment, the `onset`, `impulse`, and `shape`. The binding
supplies the animation-to-pattern mapping, the part-to-limb channel, the contact indices, stride, maximum cadence,
stance window, and sole point count. The project tuning supplies material friction, gravity, medium, step and slope
limits, tick rate, slip threshold, and stop speed. No other source authors horizontal motion, and no
channel reads an animation foot velocity.

## Accounted channels

| Channel | Writer | Actuator | Budget | Failure |
|---|---|---|---|---|
| Vertical height | Kernel height plan | Support-height plan; body proxy placed on the support; normal velocity absorbed | `LiftWork = m g delta_h` under `LiftActuatorBudget`; no free potential energy | Missing support holds or falls back; step height capped |
| Facing and yaw | Kernel turn channel | `dL = tau dt`; turn rate follows the achieved speed | Angular ledger; `YawCap` | `YawCapClipped`; `TurnSlip` is a diagnostic |
| Collision response | Kernel | Collide-and-slide; normal impulse and kinematic tangential slide | Normal impulse and energy; slide accounted | Penetration fallback; blocked state |
| Display root | Display stage | `PoseCorrection` plus `DisplayRootResidual` on the canonical body proxy | One visible-offset cap per tick and per plant, one ledger | Clamp and flag; canonical state never moves |

These channels are not claimed as contact-impulse physics. Each names its writer, its energy or momentum budget, and its
fallback. Contact torque is not part of the model, and the load QP has no moment equation.

## Animation and authoring boundary

The animation owns pose, a phase proposal, a contact plan, anchors, and the report. It also proposes the next
`DriveDirective`: the active animation IDs, their Q16 weights, the contact index per limb, and the release tick per
plant. None of those is a force.

The drive and its reverse lobe come from the profile through the active rows and the plants. The drive direction is the
row's impulse vector in character space, rotated by the body facing. The transition brake is not authored and does not
come from the animation. The animation therefore influences phase, contact proposals, anchors, and the proposed
directive; it never authors force or body state, and it cannot veto a contact the kernel has confirmed. A proposal is
executable only after the coupling commits it; an anchor or report residual feeds a bounded pose correction and a
next-tick contact correction. Force feedback is a pose response that reads the kernel's force; it cannot write force.

The split keeps one author per source: the designer authors the drive through the profile, the binding names the
animations, parts, contact indices, and limb channels, and the project tuning sets the material and gravity values. A
host that scales animation foot motion does not change the drive.

Two causal checks enforce the boundary. Scale the animation's foot motion by two at fixed `mu`: body speed
must not change; only phase, contact proposals, anchors, and the pose may. Run the same tick with a null pose backend:
the kernel must not gain speed without a confirmed plant, and the animation must not write body state.

The binding's stance window does bound the drive window. A shorter window spreads the same net over fewer ticks and can
change the cone clip and the delivered impulse. The binding is therefore timing and presentation data, not a
purely cosmetic layer; it still cannot add an impulse value.

## Energy ledger

| Field | Sign and source |
|---|---|
| `ActuatorWorkIn` | `>= 0`; drive work booked by the ledger, accounting only |
| `GravityWork` | Signed; slope impulse and medium feed-forward |
| `ContactWork` | Signed; the transition brake and a row's reverse lobe |
| `BrakeWork` | `<= 0`; explicit actuator energy removal |
| `FrictionDissipation` | `>= 0`; the sliding work at the contact points; never regenerated |
| `ContactImpactLoss` | `>= 0`; collision normal impulse loss |
| `ForcedWork` | Signed; external impulse work |
| `DampingWork` | `<= 0`; medium linear damping work |
| `RegenStored`, `RegenWorkIn` | `>= 0`; granted regen released at `eta <= 1`; a separate source |
| `LiftWork`, `LiftActuatorBudget` | `>= 0`; the height plan and its budget |

The drive's forward lobe books `ActuatorWorkIn`; a reverse lobe and the transition brake book `ContactWork`. No
energy value scales an impulse: the drive delivers the authored impulse in full and only the cone and the slope
gravity limit it. Slope work is not actuator work. The transition
brake is dissipative, never reverses the velocity, and never regenerates. Only `BrakeWork` may feed `RegenStored`;
friction, impact, and the transition brake never do. The cone clip is a `ClippedWork` diagnostic, not a dissipation
row. The ledger closes within its documented work quantum, and every clipped impulse is reported with a reason.

## Angular ledger

| Field | Meaning |
|---|---|
| `YawImpulseIn` | Signed `tau * dt` from the turn channel, plus the external yaw term, admitted under `YawCap` |
| `ReactionImpulse` | Signed accounted reaction; the sink and source for the turn channel |
| `ContactTorqueImpulse` | Fixed zero; contact torque is not modeled |
| `YawMomentum` | Per-tick and cumulative yaw momentum |
| `YawCap` | Per-tick and cumulative cap; `YawCapClipped` when exceeded |

Closure is `delta YawMomentum = YawImpulseIn + ReactionImpulse + ContactTorqueImpulse`, checked within one quantum. The
turn channel writes facing as an accounted rate and never changes speed. An external impulse contributes
`dL = (r x J_ext)_z` with `I_zz = 0.15 m^2 * m`; the vertical lever arm is ignored (`OffsetIgnored`). A turn request
above what friction supports still writes the designed facing and reports `TurnSlip`; the travel direction changes only
through the row's drive inside the cone.

## Determinism scope

| Scope | Guarantee |
|---|---|
| Kernel fixed-point step | Bitwise across supported platforms; golden vectors |
| Quantized interfaces | State snapshots, hashes, rollback, and messages are byte-comparable |
| Directive | Numeric animation IDs, Q16 weights, contact indices, release ticks; recorded in replay |
| PCMF field and solve | Canonicalized decision record: top-k order, quantized weights and phase, fixed iteration order, LOD and mode, plan ids, field and skeleton epochs |
| Full closed loop | Deterministic replay of the input snapshot, the committed directives, the host-probe evidence, the plant records, the ledgers, the corrections, and the display residual |

A floating PCMF in the loop does not inherit the kernel's bitwise guarantee. The full-system claim is deterministic
replay of the recorded decision set and host-probe evidence, not bitwise equality of floating math across platforms.

## Host trust

The host is trusted for geometry, support, surface velocity, and load and CoP evidence within the supported envelope:
8 limbs, 4 sole points per limb, a bounded probe count, the declared footprint and reach, and a valid probe and
snapshot hash. The kernel validates units, ranges, footprint, reach, surface-speed bound, load-share sum, CoP
containment, and hash identity. It does not reconstruct a physically consistent world from malformed evidence. A
rejected evidence set produces no propulsion and a quality flag, not invented support.

## Claim table

| Claim | Status |
|---|---|
| Horizontal displacement, horizontal velocity, and contact load are contact-impulse physical | Kernel core |
| The drive is a per-row signed impulse: onset, gross forward lobe, sampled shape, transmission | Kernel and bank |
| The row direction is the authored character-space impulse vector, rotated by facing | Kernel and bank |
| The transition brake is body-level, distributed by load, capped at `m|v|`, dissipative, and never regenerates | Kernel |
| The authored impulse is delivered in full; the cone and slope gravity are its only limits | Kernel |
| The energy ledger books every source and loss and closes within its quantum | Kernel |
| Speed is an outcome; no kernel path reads a speed setpoint | Kernel source scan |
| The animation cannot write body state and has no body-state field | Contract and kernel |
| The animation proposes the next directive; the coupling commits it | Contract and coupling |
| The display root cannot write canonical body state | Contract and display stage |
| Facing is an accounted channel with an angular ledger and cap | Kernel |
| Vertical height is an accounted support plan; the lift work is booked | Kernel height plan |
| Collision slide is accounted | Kernel |
| Contact torque does not drive yaw; yaw is accounted | Kernel |
| Multi-contact load uses a per-limb CoP/support-polygon QP; single support is always feasible | Kernel |
| Upright, yaw-only, quasi-static load; no CoM offset, inertia tensor, pitch, roll, fall, or landing impulse | Model property |
| Ballistic flight, jump, fall, and landing impulse | Out of scope |
| Full-system bitwise determinism | Not claimed; the kernel fixed-point path is bitwise |
| PCMF data, performance, and terrain gates | Open, not measured |

## Related documents

- [Drive model](DriveModel.md): the drive channel and its invariants.
- [Locomotion profile](../Reference/LocomotionProfile.md): the designer's authoring surface.
- [Frame pipeline](FramePipeline.md): the tick order that applies these channels.
- [Kernel](Kernel.md): the contact solve and the accounted height and facing channels.
- [Numeric model](../Reference/NumericModel.md): the full field list and error bounds.
