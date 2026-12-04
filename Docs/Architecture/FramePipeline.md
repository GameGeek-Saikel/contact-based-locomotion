# Frame pipeline

The normative order of one tick, from input to the render snapshot, and the latency, replay, and degradation rules that
follow from that order. The kernel stages are the drive model's order; this page adds the query, prediction, animation,
report, correction, commit, and snapshot around them.

## Stage order

```text
tick N
  1  Input           direction, magnitude, turn, movement-input presence
  2  Intent          unit direction, magnitude, drive enable
  3  Directive       apply the committed DriveDirective for N
  4  Contact         host probe evidence -> contact budget and per-limb load
  5  Resolve         active rows and weights -> one ResolvedRow per limb
  6  Plants          open, advance, enable, close; sample onset, net impulse, curve
  7  Brake           transition brake on a grounded no-input or intent-direction-change tick
  8  Support         strength-limited up-slope force, ramped and distributed by load
  9  Demand          signed curve share per plant
 10  Cone            one resultant per plant; brake first, then support and drive scaled
 11  Gravity         slope tangential impulse with a confirmed contact
 12  Forced          external impulse and its yaw term
 13  Integrate       v += (J_brake + J_support + J_drive + J_gravity + J_forced) / m;
                     drive and support as sustained impulses: p += 0.5 * (v0 + v1) * dt
 14  Slide           collide and slide; normal removal; lift work on a riser
 15  Facing          accounted yaw rate from the turn channel
 16  Write           quantized state, plant counters, energy and angular ledgers, report
 17  Query           state N, support and contact, applied directive, aim, contact frames
 18  Predict         report channels the applied directive supports for tick N*
 19  Animation eval  pattern select -> pose N; propose directive N+1
 20  Report          pose, phase proposal, anchors, force echo, proposed directive
 21  Correct         predicted and actual report; bounded pose correction; debt ledger
 22  Commit          validate the proposed directive for N+1 and commit it
 23  Snapshot        quantized state, contact snapshot N, report, directive slots, display residual
```

Stages 1 to 16 are the kernel order; stages 17 to 22 are query, prediction, animation, report, and coupling; stage 23
records the result. Input produces intent and never writes body state. The kernel is the only writer of horizontal
position and velocity. The animation owns pose, the phase proposal, the contact plan, anchors, the report, and the
proposed directive. The coupling owns the directive slot, prediction, correction, and the ledger, and is never a second
body writer.

Stage 13 splits the impulse channels by when they act. The drive and the ground-strength support are **sustained**
impulses: a plant spreads its authored row and the support force over the whole tick, so the velocity takes the full
`dv = (J_drive + J_support) / m` and the position takes the trapezoid share `0.5 * dv * dt` for those channels. The
brake, the slope gravity, and the external impulse stay instantaneous at the tick boundary and keep the full
`v_after * dt` contribution. Both parts run through the same
fixed working layer, so the split is fixed-point deterministic and allocates nothing. The rule is the one the Studio
replay uses (`Tools/src/core/simulation/drivePreview.ts`), so a one-shot tick-by-tick position matches the kernel.

The directive is causal. Tick N executes only the directive committed at the end of tick N-1. On a replan tick the
animation proposes the directive for N+1 from query N; the proposal cannot affect tick N. The coupling validates it
against the corrected report and commits it at the tick boundary. A refresh keeps the active animation set and the
contact indices; a change releases only the plants whose contact index or release tick changed.

The predictor runs after the query and before the animation evaluation, because the animation consumes the predicted
contact of the current tick. The drive does not read the prediction: a plant exists only when the kernel's own probe
confirms it, and the directive selects rows, not contacts. Displacement never waits for a report.

Prediction adds no drive, confirms no contact, and cannot make a planned plant real. A plan-confirmed speculative
contact may carry a bounded pre-contact normal ramp; the ramp is a request booked as prediction debt, never a drive
impulse, so it cannot move the body. Stage 21 corrects the same-tick pose and carries the contact and force residual
into tick N+1.

## Frequencies

| Stage | Frequency |
|---|---|
| Input sampling | Event-driven; merged at the tick boundary into one snapshot |
| Stages 2 to 16 | Physics tick |
| Query, prediction, and animation evaluation | Physics tick; LOD may lower the distant pose and contact rate |
| Directive proposal and commit | `ReplanTick` when no committed directive covers the tick or at the configured replan interval; every other tick is a `LeaseTick` |
| Render | Variable rate, interpolated |

The fixed step defaults to 60 Hz and comes from the project tuning's tick rate. The field weights are O(K) and the pose
decode is O(Jd); there is no per-character database search, and the kernel ticks at the fixed rate for every character.

## Latency

| Data | Produced | Applied |
|---|---|---|
| `DriveDirective` for tick N | Coupling, end of N-1, or a carried lease | Kernel, tick N |
| `DriveDirective` draft for N+1 | Animation, `ReplanTick` N | Validated and committed at the end of N; kernel N+1 |
| Lease extension | Coupling, `LeaseTick` N | Kernel N+1; replay |
| `MotionQuery` N | Kernel, after state N is written | Animation, tick N |
| Predicted report N* | Coupling, after the query | Animation and correction, tick N |
| `MotionReport` N | Animation, tick N | Correction and commit, tick N; next prediction |
| Phase epoch and pattern | Animation and coupling, end of N-1 | Query and animation, tick N |
| Contact snapshot N | Kernel, tick N | Kernel, tick N; `SnapshotAge` is 0 only for a current probe |
| `DisplayRootResidual` | Display stage, tick N | Render, tick N; replay |
| Final pose N | Animation, tick N | Render, tick N |

The directive for tick N never comes from a proposal made at N. The first tick, teleport, rollback, mode switch, a stale
report, contact loss, or an invalid directive falls back to the last actual directive and releases the affected plants.
`SnapshotAge` is 0 only where a current probe exists, and an old snapshot is never relabelled as current.

## Rendering interpolation

A host that renders faster than the tick rate must:

- interpolate position, facing, and skeleton pose between final pose N-1 and N;
- interpolate the visible root as canonical body proxy plus `PoseCorrection` plus `DisplayRootResidual`, and never fold
  either offset into canonical state;
- smooth the camera on render frames;
- fire animation events on ticks;
- read gameplay state from the tick snapshot.

## Display root

The canonical body proxy is the kernel position plus the accounted height and facing. It is the only body location used
by queries, contact, gameplay, and acceptance. The display root is a render-only transform:

```text
visible_root = canonical_body_proxy + PoseCorrection + DisplayRootResidual
```

`PoseCorrection` is the bounded pose offset, including the root part. `DisplayRootResidual` is the display-only
residual. Together they form the visible offset under one per-tick and per-plant cap from the morphology profile. They
cannot write canonical state, query fields, support, contact, anchors, or phase. An exceeded cap clamps and flags;
neither component becomes canonical displacement. The display stage is the single residual writer.

## Replay

Kernel replay frames store the tick, the `InputSnapshot`, and the state hash. The motion replay bundle adds:

- the committed and proposed directives, with their active animation IDs, Q16 weights, contact indices, release ticks,
  validity, and lease;
- the contact evidence hash and the host probe record;
- the plant records: ids, contact indices, limb clocks, remaining and delivered impulse, enable and release ticks;
- the curve samples and row references sampled at the plant open and enable ticks;
- the transition-brake impulse, the cone lambda, and the energy and angular ledgers;
- the phase epoch and weights, the field and skeleton epochs, the contact holes, the prediction debt and repayment;
- `PoseCorrection`, `PoseRootOffset`, and `DisplayRootResidual` with their ledgers;
- the LOD and job schedule and the floating-point mode.

A replay of the same input, the same committed directives, and the same host-probe evidence must produce the same state
hash, pose, report, and display root.

## Degradation

| Order | Degradation |
|---|---|
| 1 | PCMF LOD: field top-k, pose rate, swing-probe count |
| 2 | Distant-character contact and IK detail |
| 3 | Shared or held pose at distance |
| 4 | Field update rate |

Physics steps and the near-character contact solve keep their fixed rate. Degradation changes pose and contact quality,
never kernel authority or displacement.

## Related documents

- [Drive model](DriveModel.md): the kernel stages in this tick.
- [Kernel](Kernel.md), [Coupling](Coupling.md): the body half and the contract half.
- [Contact plan](ContactPlan.md): the plan slot, draft, and lease.
- [Latency](Latency.md): the predictor and corrector.
- [Phase model](PhaseModel.md): the phase the animation proposes.
- [Motion adaptation](MotionAdaptation.md): the pose solve.
- [Claim boundary](ClaimBoundary.md): which stages write which channel.
