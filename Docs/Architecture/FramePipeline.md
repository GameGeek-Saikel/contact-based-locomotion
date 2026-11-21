# Frame pipeline

## Stage order

```text
render frame
  input sample
  fixed tick loop
    tick N
      1. Input          -> MotionIntent + traction request
      2. Steering       -> state intent with world direction and turn rate
      3. Authority      -> AuthorityGrant arbitration
      4. Contact program-> support policy, force/impulse plan
      5. Plan apply     -> AppliedPlanId: committed plan with
                           PlanValidFrom <= N < PlanValidTo
      6. Predict        -> PredictedReport N* from N-1/state N-1/applied plan
                           validate: plan/phase window, anchor, confidence,
                           contact state; PreContactImpulse is separate
      7. Kernel.Step    -> state N using the applied plan: horizontal/contact
                           state, accounted height/facing
      8. Motion query       -> state N, reachable trajectory, force/contact,
                           supports, contact frames, environment, phase/plan, aim
      9. PCMF           -> pattern select -> field weights -> base pose
                           -> contact solve -> pose N
                           on ReplanTick: draft plan N+1 with expected load -> validate
     10. Motion report      -> phase proposal, draft plan (replan) or none (lease),
                           anchors, travel, slip, quality
     11. Coupling       -> correct N* against N; on ReplanTick validate the draft
                           against the corrected report; on LeaseTick carry/extend
                           the lease; bounded pose offset; debt ledger
     12. Commit         -> on ReplanTick, coupling promotes the accepted draft to
                           CommittedPlan for N+1; a refresh keeps PlanId; a change
                           releases anchors. On LeaseTick, no commit (LeaseExtended)
     13. Snapshot       -> shape/contact snapshot N, tick kind, plan slot,
                           display-root residual
  render interpolation of final pose N-1 and N
```

Input produces intent and a traction request. It never writes body state. The authority grant sets what the character may attempt; the contact program turns it into a support/force plan. The kernel writes horizontal/contact state and the accounted height/facing/collision channels. The PCMF writes pose, a phase proposal, a contact plan draft, anchors, and the report. The coupling layer predicts/validates/corrects and never becomes a second body writer.

The plan slot is causal. On a `ReplanTick`, `N` executes the plan committed at the end of tick `N-1`; a draft produced at `N` cannot affect tick `N`. The coupling layer, as the sole plan committer, validates the draft against the corrected report and commits it after correction; the committed plan applies at the next tick boundary. A `LeaseTick` has no draft and no commit: the committed lease is carried or extended, and `ProposedPlanId` is 0. A refresh keeps `PlanId`/`PhaseEpoch`; a committed change releases only changed anchors. See [Contact plan](ContactPlan.md).

This is the only normative tick sequence. The `Overview`, `Latency`, and paper use the same order; any other sequence is a baseline/example. See [Claim boundary](ClaimBoundary.md), [Phase model](PhaseModel.md), and [Contact plan](ContactPlan.md).

## Frequencies

| Stage | Frequency |
|---|---|
| Input sampling | Event-driven |
| Intent and authority | Physics tick |
| Kernel step | Physics tick, 60 Hz by default |
| PCMF pose/solve evaluation | Physics tick; LOD may lower distant pose/contact rates |
| Plan draft/commit (`ReplanTick`) | Every 4/8/16 ticks by tier; other ticks are `LeaseTick` |
| Contact solve | Physics tick for near characters; LOD may reduce swing probes |
| Render | Variable rate, interpolated |

There is no per-character database search. The field weights are O(K) and the pose decode is O(Jd); the kernel stays at 60 Hz for all characters.

## Latency

| Data | Produced | Applied |
|---|---|---|
| `TickKind` for tick N | Coupling, tick N | Predictor, commit logic, replay |
| `CommittedPlan` for tick N | Coupling, end of last `ReplanTick` (or lease) | Kernel, tick N |
| `PlanDraft` for tick N+1 | PCMF, `ReplanTick` N | Validated and committed at the end of the replan tick; kernel N+1 |
| Lease extension | Coupling, `LeaseTick` N | Kernel N+1; replay |
| `MotionReport N*` (predicted) | Coupling, tick N | Kernel, tick N |
| `PhaseEpoch`/pattern | Coupling/PCMF, end of tick N-1 | Kernel/PCMF, tick N |
| `MotionReport N` (actual) | PCMF, tick N | Correction, commit, and next prediction |
| `MotionQuery` | Kernel, tick N | PCMF, tick N |
| Contact snapshot | Kernel, tick N | Kernel, tick N; `SnapshotAge=0` only on a current probe/predicted snapshot, otherwise age 1 fallback |
| `DisplayRootResidual` | Display stage, tick N | Render, tick N; replay |
| Final pose N | PCMF, tick N | Render, tick N |

The plan for tick `N` is committed before the tick starts on a `ReplanTick`, or leased from the last replan tick on a `LeaseTick`, and never comes from a prediction made at `N`. The predictor serves report channels consistent with the applied plan: a support channel is predicted only when the plan is valid, the phase window contains the tick, the anchor or planned foothold is valid, and confidence passes; predicted impulse is capped. Contact prediction is `Confirmed`, `PlanConfirmedSpeculative`, or `UnpredictedTransition`; a zero-age claim requires `SnapshotAge=0`; a plan-confirmed speculative contact uses a bounded pre-contact ramp and books prediction debt, and an unpredicted transition records a hole (rate, impulse, duration) rather than assuming holes are absent. See [Latency](Latency.md) and [Contact plan](ContactPlan.md).

A plan refresh keeps `PlanId` and `PhaseEpoch` and does not release anchors. A committed change is the only plan event that releases an anchored limb whose support or foothold changed. The first tick, teleport, rollback, mode switch, stale report, contact loss, or invalid plan uses the last actual report and releases anchors. The predicted path is the normal path; the latch is a fallback.

## Rendering interpolation

A host that renders faster than the tick rate must:

- interpolate position, facing, and skeleton pose between final pose N-1 and N;
- interpolate the visible root as canonical body proxy plus `PoseCorrection` plus `DisplayRootResidual`; never fold either offset into canonical state;
- smooth the camera on render frames;
- fire animation events on ticks;
- read gameplay state from the tick snapshot.

The reference demo may render the latest tick pose for deterministic replay; that is a host choice, not a contract requirement.

## Display root

The canonical body proxy is the kernel position plus the accounted height/facing. It is the only body location used by queries, contact, gameplay, and acceptance. The display root is a render-only transform:

```text
visible_root = canonical_body_proxy + PoseCorrection + DisplayRootResidual
RootDelta is canonical only; PoseRootOffset is reported separately.
```

`PoseCorrection` is the bounded pose offset including `PoseRootOffset`; `DisplayRootResidual` is the display-only residual. Together they form the visible offset, with one per-tick/per-plant cap from the morphology profile. They cannot write canonical state, query fields, support, contact, anchors, or phase. A cap exceed clamps and flags; neither component is converted into canonical displacement.

The reference display grounding and `--rm` root-motion path are debug/comparison paths. They are outside target authority, replay, and acceptance; acceptance runs with both disabled. The target display stage is the single residual writer.

## Replay

Kernel replay frames store the tick, input, state hash, host probe/snapshot hash, and snapshot age. PCMF replay restores the field phase/weights, skeleton id, field epoch, geometry hash, pose history, transitions, tick kind (`Replan`/`Lease`), applied and proposed plan ids with plan validity, lease extension, expected load, `PreContactImpulse` requests, anchors, force-response state, contact holes, energy and angular ledgers, `PoseCorrection`/`PoseRootOffset`, display-root residual and ledger, job schedule/LOD, floating-point mode, and the correction ledger. A replay of the same input/field/evidence bundle must produce the same pose, report, and display root.

## Reference demo

The fused reference demo currently runs Motion Matching plus foot lock/display grounding to keep the kernel playable; that pipeline is a comparison baseline. The PCMF prototype and the `--mode pcmf` pure-animation preview exercise the motion contract, plan slots, prediction/correction, and the pose solve described above. The borrowed baseline is not evidence for the PCMF.

## Surface velocity

A stance foot moves backward relative to the body. The host writes `ContactCold::SurfaceVelocity` for each stance probe as the reverse of that relative velocity. The kernel then applies friction to the real foot-to-ground slip. When the foot matches the stride, friction is zero; when the body moves faster than the stride, friction pulls the speed difference back within the friction cone. A moving platform uses the same field. A swing foot uses a static surface.

## Degradation order

| Order | Degradation |
|---|---|
| 1 | PCMF LOD: field top-k, pose rate, swing-probe count |
| 2 | Distant-character contact/IK detail |
| 3 | Shared/held pose at distance |
| 4 | Field update rate |

Physics steps and near-character contact solve keep their fixed rate. Degradation changes pose/contact quality, never kernel authority or displacement.

For the kernel solve, see [Kernel](Kernel.md). For the contract and corrections, see [Coupling](Coupling.md). For the PCMF, see [Motion adaptation](MotionAdaptation.md). For the predictor, see [Latency](Latency.md).
