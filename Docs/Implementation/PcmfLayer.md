# PCMF layer

The physics-coupled motion field as a layer: what it reads from the query, what the field, pattern, plan, and solve produce, and what it may write.

The binding-driven phase, the planner release ticks, the pose and contact solve, and the force feedback are the layer's work; a humanoid with two limbs is the reference morphology.

## Position

| Concern | This layer |
|---|---|
| Reads | The solver-authored query for tick `N`, read-only |
| Writes | A caller-owned pose buffer and one report for tick `N` |
| Owns | Field weights, phase proposal, pattern, anchors, the proposed directive, the display residual |
| Never writes | Body position or velocity, the query, the committed directive or its lease, the coupling ledgers |

The layer sits behind the [motion contract](../Architecture/Contract.md): the query comes down, the report goes up, and the [coupling layer](../Architecture/Coupling.md) predicts, corrects, and commits. Only a committed directive is executable, and the commit is not this layer's decision. The layer contract is in [Animation layer](../Architecture/Animation.md).

## Inputs from the query

| Block | Contents |
|---|---|
| Body | Position, velocity, facing, yaw rate, accounted height, mass, mode |
| Limbs | The kernel's per-limb block of the [motion contract](../Architecture/Contract.md): `ContactIndex`, `Flags`, `PlantId`, `LimbClock`, `Remaining`, `Delivered`, `NormalLoad`, `Traction`, `Slip`, `Transmission` |
| Intent | `IntentDirection`, `IntentMagnitude`, `MovementHeld`, `TurnRequest` |
| Phase | Body and limb phase, phase rate, epoch, confidence, conflict flags |
| Supports and frames | Support point, normal, surface velocity, friction, load share, traction, centre of pressure; contact frame point, normal, gradient, sole-point index |
| Directive and pattern | Applied directive id, tick kind, lease, active animation IDs and Q16 weights, contact indices, release ticks, footholds, pre-contact impulse; pattern id, regime, direction and terrain ids, phase epoch, body and limb phase |
| Envelope | Trajectory samples, environment heights, aim yaw, skeleton id, field epoch |

Every value is fixed point on the boundary: position 1/4096 m, speed 1/65536 m/s, force 1/1024 N, impulse 1/65536 kg m/s. A teleport or rollback tick resets phase, anchors, and transitions; a field epoch change does the same.

## Field

The field is a compact set of phase-parameterized primitives, not a frame database: at most 20 primitives, each with up to 8 phase keys, and each key a full local pose. One control point of 9 normalized dimensions selects and blends them: speed, yaw rate, lateral velocity, aim offset, support tilt, step height, load asymmetry, phase rate, and signed forward velocity.

Weights use a diagonal metric per dimension and a temperature-scaled softmax over the top-k nearest anchors; the default is 4 and the display limit is 8. Blending is pose only: contact is not in the field, so a pose weight can never turn support into a partial contact. A forced primitive replaces the weight vector with one primitive for a preview and changes nothing else. Evaluation allocates nothing after initialization.

## Pattern

The pattern is the tuple (contact regime, gait direction, terrain class). Each axis selects under its own counter-based hysteresis, then the tuple is checked for compatibility; an incompatible tuple falls back in the fixed order terrain, direction, regime, and a tuple with no compatible neighbour uses walk, forward, flat with a flag.

The pattern is the single producer of the per-limb contact windows and of the support mask at a given phase. It carries the duty, the swing clearance, the support tilt, and the step height the solve reads. The baked binding view supplies the pattern regime of each animation and its stride; a pattern's built-in stride is only a fallback when the view supplies no value.

The phase rate is the achieved speed over the baked stride, clamped at the baked cadence; a clamp raises
`CadenceClamped` in `PhaseFlags` and the observability carries the state, the speed, and the cap. The planner turns
the pattern's window end into an absolute `ReleaseTick` image rather than clipping it to the horizon, and holds the
release ticks of a plant already in force on a refresh.

## Plan

A draft is produced only on a replan tick, with a bounded horizon (24 ticks by default), four foothold candidates per limb, and a support-height window checked against the query planes and the maximum step height. A draft that fails validation is reported, not repaired. A lease tick carries the committed plan and produces no draft.

Anchors seed from a confirmed contact and release on contact loss, a plan change, reach, support polytope, the slip limit, a phase conflict, a roll reseat, a failed solve, a teleport, or plan expiry. The release reason and the absolute slip are reported with the anchor.

## Solve

1. Place the pose root at the canonical body position and resolve each foot to its anchor or planned foothold.
2. Solve two-bone analytic IK, clamped to the leg reach at 0.98 of full length with the current knee direction as pole, and align the foot to the support frame.
3. Put the root at the lowest valid sole point, dropped only within reach and the root-offset cap.
4. Distribute the aim yaw over pelvis, spine, neck, and head, bounded per joint.
5. Add the bounded force response and the display residual.
6. Evaluate one full FK and write the caller-owned pose buffer.

The pose buffer carries local joint transforms and, in this prototype, a zero root delta: the pose root is the canonical position plus a bounded correction.

## Force feedback

Per-limb normal load, signed delivered impulse, remaining impulse, traction, and slip pass a deadband of 2 percent of body weight and a low-pass filter, then drive bounded pose offsets: pelvis shift, crouch, force pitch, force roll, knee flexion, torso lean, and a phase-rate offset. The input is the contract's per-limb block, so a clipped plant reads as a weaker push and a reverse drive lobe reads as a braking pose. The phase response is a proposal; kernel contact stays authoritative and a conflict is flagged, not vetoed.

A force step changes pose and phase and never writes the reference body position. Every cap is reported, so a clipped response is visible rather than silent.

## Report

| Channel | Contents |
|---|---|
| Phase | Body and limb phase, phase rate, confidence, epoch, phase and conflict flags |
| Pattern | Pattern id, contact regime, gait direction, terrain class |
| Drive echo | The per-limb drive block only: contact index, contact state, plant id, limb clock, remaining and delivered impulse, normal load, traction, slip, transmission, flags. The body-level transition brake is a per-tick drive evidence row, not a limb field. |
| Anchors | Point, plant id, age, slip, peak slip, post-grace peak slip, release reason, validity |
| Directive | Proposed directive on a replan tick, applied directive id, tick kind |
| Force response | Animation-authored response offsets, response scale, and cap flags; this is pose shaping, not applied force |
| Pose | Local joints, pose root offset, bounded correction, display residual and its ledger |
| Quality | Solve, reach, support, coverage, clamp, directive-rejected, and pose-overflow flags |

The same state is published as observability for the panel and the tests.

## Boundaries

It writes the pose buffer, report fields, its own anchors, phase, pattern, transition, and display state, and a proposed directive on a replan tick. It writes nothing else: not the query, not a directive application or lease, not a correction, not the prediction ledger, and not a body quantity.

A null backend holds the bind pose with no directive, no phase confidence, and a flag, so the coupling layer falls back to confirmed contact. A failed solve holds the last valid pose and raises the solve flag rather than writing a partial pose.

## Tests

`Test/Pcmf/PcmfTests.cpp` covers the skeleton and pose round trip, top-k weight partition and determinism, discrete support and pattern hysteresis, phase bounds and epochs, directive proposal validity and load, reach clamp, root and aim, display ledger, a force step that changes pose and phase but not the query, null-backend authority, teleport reset, terrain bounds, and the directive commit loop.

## Related documents

- [Animation layer](../Architecture/Animation.md): the layer contract.
- [Motion adaptation](../Architecture/MotionAdaptation.md): the full representation and equations.
- [Motion contract](../Architecture/Contract.md): the query and report blocks.
- [Contact plan](../Architecture/ContactPlan.md): footholds and the support schedule.
- [Phase model](../Architecture/PhaseModel.md): phase, windows, and pattern conflicts.
