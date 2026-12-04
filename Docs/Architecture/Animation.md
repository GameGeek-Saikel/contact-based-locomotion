# Animation layer

The animation layer is the physics-coupled motion field (PCMF): it turns the kernel's motion query into a pose,
a phase proposal, anchors, a contact-plan draft, and a report, and it never writes body state. This page is the
layer contract; the representation, equations, and data construction are in [Motion adaptation](MotionAdaptation.md).

A humanoid PCMF with two limbs and four sole points is the reference; the layer contract below is the same for any
morphology the binding describes.

## What it may and may not write

| May write | May not write |
|---|---|
| The caller-owned pose buffer, filled by one FK | Canonical position, velocity, facing, or height |
| A phase proposal, its confidence, and a bounded phase warp | A contact decision, a normal load, or a friction result |
| Anchor state, plant and release events, absolute slip | A drive value or timing: onset, signed drive impulse, shape share, or remaining impulse |
| A plan draft for the next tick | The applied plan, or a commit of its own draft |
| The report, including `PoseCorrection` and `DisplayRootResidual` | Another layer's state, directly or through a correction |

The kernel is the only writer of horizontal velocity; the coupling transports, validates, and corrects the report
without becoming a second writer, and the display stage applies the residual. Canonical height and facing are
accounted channels: the PCMF reads them and writes neither. A pose correction cannot add net positive work
([Claim boundary](ClaimBoundary.md)).

## What it consumes

The query is solver-authored from the post-step canonical state, never reconstructed from input
([Motion contract](Contract.md)). The PCMF reads:

| Block | Fields it uses |
|---|---|
| Identity | `Tick`, `Mode`, epochs, `FieldEpoch`, `SkeletonId`, snapshot age and hashes |
| Body and intent | `Position`, `Velocity`, `Facing`, `YawRate`, `Height`, `ContactCount`, intent direction and magnitude |
| Per limb | The kernel's drive block in [Motion contract](Contract.md): `ContactIndex`, `Flags`, `PlantId`, `LimbClock`, `Remaining`, `Delivered`, `NormalLoad`, `Traction`, `Slip`, `Transmission` |
| Phase | `BodyPhase`, `LimbPhase[L]`, `PhaseRate`, `PhaseEpoch`, confidence, conflict flags |
| Support | Per-limb planes, per-point contact frames, height window, footprints, confidence |
| Plan | Applied plan id and validity, proposed id, lease, footholds, expected load, `PreContactImpulse` |
| Trajectory | Reachable samples with available acceleration and traction |

`DeliveredImpulse` and `RemainingImpulse` are the kernel's accounting of the drive. The PCMF does not derive,
overwrite, or convert them into a body velocity; it uses them with `NormalLoad`, `Traction`, and `Slip` as the
feedback signal for pose and phase. The body-level transition brake is reported on the drive step; the PCMF reads
`DeliveredImpulse`, `NormalLoad`, `Traction`, and `Slip` as feedback. The host-hint block (style,
search tags, playback hints) is non-physical and cannot carry authority. The drive counters run in the tree, and the
PCMF consumes the block listed in [PCMF layer](../Implementation/PcmfLayer.md).

## The field

The field is a compact set of `K` phase-parameterized primitives on a shared pose basis,
`P_i(phi) = B C_i(phi) + mean`. The control point `z` is normalized. The prototype uses nine dimensions: body
speed, forward velocity, yaw rate, lateral velocity, aim offset, support tilt, step height, load asymmetry, and
phase rate. Per-limb load and force summaries and a style vector are not in the tree.

```text
w_i(z) = exp(-|| W (z - z_i) ||^2 / tau) / sum_j exp(-|| W (z - z_j) ||^2 / tau)
```

`z_i` is a control anchor, `W` a diagonal metric, and `tau` the temperature. The evaluation sorts by distance,
takes the top `k`, and renormalizes. Weight and pose cost are O(K d) and O(J d); the field searches no frame
database and allocates nothing after initialization. The basis, coefficients, anchors, metric, and temperature are
asset data ([Field asset](FieldAsset.md)); the phase that indexes the field is in [Phase model](PhaseModel.md).

## The discrete pattern

Pose weights never make contact fractional. The PCMF selects one pattern, the tuple of regime, direction, and
terrain, with per-axis counter hysteresis, then asserts it against the compatibility table in the field asset. An
incompatible tuple falls back in axis order terrain, then direction, then regime, and sets `PatternIncompatible`.

The selected pattern is the single live producer of the per-limb contact windows: offsets, order, duty, stride,
and swing clearance come from it. A pattern change is a contact event with a bounded transition, and it drafts a
new contact plan. Only a committed change advances `PlanId` and `PhaseEpoch`; a refresh keeps both.

## Phase rate and cadence clamp

```text
phaseRate = speed / stride_m
speed cap = stride_m * cadence_max_hz
```

`speed` is the achieved horizontal speed from the kernel, never the intent. `stride_m` and `cadence_max_hz` come
from the baked binding view (the field primitive stride and the bake defaults), not from an authored timing key.
At the cap the phase rate is clamped and the report sets `CadenceClamped` with the state, the
speed, and the cap; the load check rejects a row whose cycle speed exceeds the cap, so the clamp only guards
transients and descents. The rate never goes negative: a reversal changes the pattern's direction axis, not the
sign of the rate. Phase is a proposal, so an unachieved intent does not advance it, and a phase/contact conflict
is resolved in favor of the kernel contact.

## The contact-constrained solve

One solve replaces the separate foot-lock, display-grounding, and ground-rebase passes.

1. Select the pattern and blend the base pose and the root and limb targets.
2. On a replan tick, draft the plan for the next tick; on a lease tick, carry the committed lease. The current
   tick uses the plan committed at the previous tick boundary, and the PCMF never commits.
3. Project the pose onto world anchors, contact frames, joint limits, leg reach, the lowest valid sole point, and
   the aim target. The foot target lies in its support frame.
4. Roll the foot, shift the pelvis, and lean the torso from the support state.
5. Add the per-limb force response and the bounded transition decay.
6. Evaluate one global FK and write the pose buffer and the report.

Constraints have a fixed priority: hard limits, then the confirmed anchor and its support polytope, then reach and
root height, then aim, then force response, then the pose prior. An infeasible hard constraint releases the
lowest-priority anchor or aim and reports a reason; it never violates a joint limit or the support polytope
silently. The solve is deterministic: a warm start from the previous pose, fixed iteration order and tie-break,
no wall clock, and no allocation after initialization.

## Per-limb force feedback

| Query channel | Pose and phase response |
|---|---|
| `NormalLoad` and load share | Pelvis shift and roll, stance knee flexion, foot pitch and toe roll, torso counter-lean |
| `DeliveredImpulse` | Phase rate, foot placement timing, arm swing, torso pitch |
| `RemainingImpulse` | Extension timing and anticipatory crouch or lean |
| `Traction` | Lean and the bounded direction rate |
| `Slip` | Grip, stance widening, pelvis drop, ankle torque |
| Contact loss | Anchor release, lift, and swing recovery |

Each channel drives a bounded offset; none translates the body. The response is filtered with a short low-pass,
applies a deadband, and is clamped per joint and per root offset. It is a pure function of the query, so a force
step changes pose or phase and the only path from an impulse to displacement remains the kernel's own solve. The
full force model is in [Motion adaptation](MotionAdaptation.md).

## The report

The report carries the evaluated pose after its one FK, the phase proposal and per-limb confidence, the anchors
with plant and release events, canonical `RootDelta`, the plan draft with the applied and proposed ids,
`PoseCorrection`, `DisplayRootResidual` with its per-tick and per-plant ledger, contact holes, and quality flags;
the display residual has one stage downstream of the solve. The report never writes canonical state, and a rejected
report cannot advance the plan slot.

`PredictedReport` is a strict subset: contact state, anchor or planned foothold, support plane and frame id, phase
and confidence, plan id and epoch, validity, and reason bits. It carries no pose, travel, slip, force, display,
energy, or angular data.

## Backend contract

```text
Evaluate(const MotionQuery& query, MotionPoseBuffer& pose) -> MotionReport
```

A backend reads the query and nothing else from the kernel. The null backend holds the bind pose, reports
`PlanState = NoPlan`, phase confidence 0, and no predicted force, and leaves the kernel to step on confirmed
contact alone. Swapping backends for the same contact input leaves the kernel state unchanged.

## Limits

The body model is upright and yaw-only: no pitch, roll, falling, landing impulse, or contact torque. A missing
support is missing contact, not flight. The interface is per limb: two, four, six, or eight channels share phase,
anchor, plane, and force semantics. The prototype covers a humanoid; the six-leg slice is a static stance test, and
no dynamic multi-leg gait is claimed. The planning reference is 15 µs per character, on a shared field with one FK
and one contact pass; no measurement is claimed ([Performance budget](../Reference/PerformanceBudget.md)).

## Related documents

- [Motion adaptation](MotionAdaptation.md): the full representation, equations, and construction.
- [Field asset](FieldAsset.md): the binary asset and its authoring blocks.
- [Phase model](PhaseModel.md): phase, patterns, and their events.
- [Contact plan](ContactPlan.md): the plan lifecycle and lease.
- [Motion contract](Contract.md): the query and report fields.
- [Drive model](DriveModel.md): the impulse the kernel resolves.
- [Status](Status.md): the canonical matrix.
