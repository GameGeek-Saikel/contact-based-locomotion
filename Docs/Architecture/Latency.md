# Latency

Animation-first pipelines run movement before animation, so the report that closes the loop is one tick old. This page specifies the target predictor-corrector design. The reference backend still latches one tick; that is a comparison baseline, not the architecture.

## The problem

At 60 Hz one tick is 16.7 ms. The latched baseline order is:

```text
tick N
  intent -> authority -> movement state
  Kernel.Step uses report N-1 and contact snapshot N-1
  MotionQuery N from state N
  Animation.Tick -> pose N and report N
  Coupling.Latch(report N) -> served at N+1
  Reconcile -> pose offset N
```

The kernel therefore decides contact forces from the previous tick's support phase and anchors. Input can change the intent at tick N, but the contact response uses tick N-1. The same pattern exists in animation-first engine pipelines: animation runs after movement, and the report that closes the loop is one frame old. Unreal Engine's newer movement stack, Unity's animate-physics mode, and Godot's deferred animation update all expose some form of this ordering problem. The research notes record the one-frame update pattern in [animation engineering](../Research/animation-engineering.md).

The one-tick latch is honest and deterministic. It is also avoidable in steady state: a planted foot usually stays planted, its anchor does not move, and its support plane changes slowly. Prediction can carry those facts forward for one tick; correction can absorb the cases where the guess was wrong.

## Reference baseline

The reference backend still serves the previous tick's report and the previous contact snapshot. It is deterministic and useful for comparison, but it is not the target. The target predicts the current report, serves it to the kernel, and corrects against the actual report after the pose is evaluated.

## Target schedule

```text
tick N
  1. Input, intent, authority
  2. Apply the committed plan for N (committed at the last ReplanTick, or a
     carried/extended lease)
  3. Predict report N* from actual report N-1, state N-1, intent, tick delta
  4. Predict contact snapshot N* from snapshot N-1 and state N-1; tag SnapshotAge
     (0 only when a pre-step probe or predicted snapshot is used)
  5. Kernel.Step(state N-1, applied plan N, snapshot N*, report N*) -> state N
  6. MotionQuery N from state N
  7. Animation.Tick(query N) -> raw pose N, actual report N
  8. PCMF solves pose N; on a ReplanTick it drafts plan N+1 and validates
  9. Reconcile(predicted N*, actual N):
       a. same-frame pose correction -> final pose N, before shape snapshot and render
       b. bounded contact/velocity correction carried into tick N+1
       c. ledger update, flags, fallback
 10. On a ReplanTick, coupling commits the validated plan N+1 at the boundary;
     on a LeaseTick, coupling carries/extends the lease (no draft, no commit)
 11. Publish contact snapshot N, actual report N, applied/proposed plan ids, and display residual for tick N+1
```

The kernel consumes a **current-tick predicted report** instead of a stale actual report, but it consumes a **committed plan**, not a fresh prediction. A lease tick carries the plan; only a replan tick creates and commits a new one. The animation still runs after the kernel, because it needs state N to pose the body; the predictor fills the report gap rather than reversing the pipeline. A draft created at N cannot affect the kernel at N.

## Prediction

The predictor is a pure function of explicit inputs. It does not read wall-clock time and does not depend on registration order.

### Inputs

- Actual report N-1: per-channel phase, anchor, planted point, support normal, ground offset, blend, quality flags.
- Canonical state N-1: position, velocity, facing, angular velocity.
- The `CommittedPlan` in force for N, its `PlanValidFrom/To` and lease, `FieldEpoch`, and `SkeletonId`.
- Current intent and authority: desired direction, speed, turn, support request.
- Tick delta and contact snapshot age.

### Outputs

- `PredictedReport N*`: per-limb contact state, anchor/foothold, support plane/contact-frame id, phase/confidence, applied plan id/epoch, validity mask, and reason bits. It does not contain pose, travel, slip, force, display, hole records, energy, or angular data.
- A `PreContactImpulse` request for a plan-confirmed plant, separate from the predicted report; the kernel consumes it under its budget.
- A per-limb contact state: `Confirmed`, `PlanConfirmedSpeculative`, or `UnpredictedTransition`.
- A prediction reason bit set for diagnostics: first tick, phase change, anchor release, teleport, stale input, contact count change, state discontinuity, plan lease.

### Rules

| Contact state | Prediction | Validity |
|---|---|---|
| `Confirmed`: support, anchor confirmed, same applied plan and phase for at least two ticks, `SnapshotAge = 0` | Keep the anchor fixed in world space; keep the support plane; advance a moving platform by its surface velocity | `Stable`, current-tick (age 0) |
| `PlanConfirmedSpeculative`: committed plan has a plant/loaded window for the limb, the phase window contains the tick, the planned foothold/contact frame is valid, and confidence passes | Emit a bounded `PreContactImpulse` request up to the planned limb load over at most `PreContactTicks`; no predicted report force, no tangential propulsion, no confirmed anchor until the report confirms. The planned foothold is a speculative anchor; slip is charged only after confirmation | `Stable` with `Speculative` flag; age 0 for the plan, not for the contact |
| `UnpredictedTransition`: plant/release/landing/flight not in the committed plan, or a validity gate fails | No predicted force for that channel; use the last actual contact state; record a contact hole | `Fallback` |
| Swing | Keep the swing phase; do not use the anchor for propulsion; keep the last plane as a diagnostic only | `Stable` or `Uncertain` by phase age |
| Contact count changed, anchor released, plan change, or quality flag raised | No prediction for that channel; use the last actual report | `Fallback` |
| First tick, teleport, rollback, mode switch, or report older than one tick | No prediction for the whole report; use the existing latch and mark `PredictionFallback` | `Fallback` |
| LOD-skipped pose tick with a valid plan lease | Keep the committed plan and confirmed anchors; label the channel `PlanLease` | `Stable` within the lease; not a fresh confirmation |

A speculative contact is a plan-confirmed request, not an invented contact and not a predicted force. The predictor emits `PreContactImpulse` only when the plan committed the plant before the tick, the phase/confidence gates pass, and the request stays within the plan's limb load and impulse cap. The kernel may apply it under `B_pos`/brake authority; a request that is not confirmed within `PreContactTicks` becomes an `UnpredictedTransition` hole. Applied pre-contact impulse books prediction debt; the correction repays or clips it.

A swing foot that is about to land stays swing unless the committed plan confirms the plant; the kernel does not pre-load an unplanned landing. A support foot that is about to lift stays support for the predicted tick unless the animation has already released it; the correction handles the one-tick error.

### Plan lease and LOD

A committed plan is valid for `[PlanValidFrom, PlanValidTo)` and carries `PlanLeaseTicks`. On a `LeaseTick`, no draft or commit occurs; the coupling carries the plan or extends `PlanValidTo` by one tick. When the PCMF pose rate is reduced for a distant character, the kernel still ticks at its fixed rate and applies the same committed plan. The predictor may keep confirmed anchors and the plan for the lease, labeled `PlanLease`, instead of falling back on every skipped pose tick.

The lease preserves a schedule; it does not confirm a new contact or extend the zero-age claim. At the next PCMF evaluation, the plan is refreshed or replaced under the normal rules. If the lease ends before a new commit, the channel falls back and releases anchors.

### Contact holes

Every transition is classified, and holes are measured rather than assumed absent:

| Metric | Definition |
|---|---|
| Hole rate | Stance-limb-ticks with no applied normal impulse while the applied plan expects support and the state is `UnpredictedTransition`, divided by total stance-limb-ticks in the scenario |
| Hole impulse | Missing normal impulse over one hole event, `|ExpectedNormalImpulse - AppliedNormalImpulse|`, in kg*m/s |
| Hole duration | Consecutive ticks in one hole event |

A hole record carries limb, start tick, duration, missing normal impulse, peak planned force, state, and reason. A failed plan-confirmed ramp is recorded as a speculative miss; it becomes a hole only if it persists beyond the pre-contact window. Evaluation reports hole rate, maximum hole impulse, and maximum hole duration per scenario against thresholds declared before the run; a missing `ExpectedNormalImpulse` makes the plan invalid. No hole may be silent.

The zero-age claim is limited to steady support: `Confirmed` contact, same `AppliedPlanId`, unchanged anchor, `SnapshotAge = 0`, and the phase window present for at least two ticks. A plan-confirmed speculative contact, an LOD-leased tick, and an unpredicted transition do not claim confirmed-contact age 0.

### Why the anchor is kept, not extrapolated

A planted foot should not move relative to the ground. Extrapolating the anchor from body velocity would predict the foot sliding, which is exactly the error the system is trying to remove. The correct prediction is: the anchor stays, the body moves. The support plane may move only when the host reports a moving platform. The planted point follows the support plane, not the body.

### Contact snapshot

The kernel also reads the host's contact snapshot. Its age is explicit in the query/report:

1. **Report-only (phase 1).** Keep snapshot N-1 (`SnapshotAge = 1`) and predict only the report. The contact geometry is the previous tick's; the report prediction fixes the support state. This is the smallest change and the fallback for every tier.
2. **Current-tick snapshot (phase 3).** Probe the predicted body position before the step, or advance the previous contacts by the predicted body delta, then re-probe after the step. This gives `SnapshotAge = 0` for the near tier within its probe budget.
3. **Mid/far tiers.** Use the host snapshot with `SnapshotAge = 1` unless the declared probe budget includes a pre-step probe; never relabel an old snapshot as current.

The report prediction is required. The current-tick snapshot is a near-tier option and a cost decision, not a global no-stale-latch claim. A zero-age contact-input claim requires `SnapshotAge = 0` plus the steady-support conditions above.

## Correction

The actual report N is compared with the prediction N*. The residual is not thrown away, and it is not allowed to become a second displacement writer.

### Pose correction

The final pose is corrected before the shape snapshot and render:

- Foot anchor residual: move the planted foot to the actual anchor through the existing two-bone IK / pose offset path. The correction is bounded by the leg reach and the pose offset limit.
- Support plane residual: rotate the foot to the actual plane within the foot pitch limit.
- Phase residual: if the actual phase differs, release the anchor and let the swing pose recover; do not snap the foot across a step.
- If the residual exceeds `MaxPoseCorrectionMeters`, release the anchor, set a quality flag, and let the next tick's animation recover. A visible snap is worse than a small residual.
- Display-root residual is applied after the pose correction and before the shape snapshot. It is clamped to the per-tick and per-plant caps and never written back into canonical state or the anchor.

### Contact and velocity correction

The body has already advanced using the predicted contact. The correction is applied to the next step's contact input, not directly to the body:

- Adjust the next contact budget or support constraint by the residual, bounded by the same authority, brake authority, and positive energy budget as a normal step.
- Never add positive work beyond `B_pos`; a correction that would add energy is clipped and flagged. A negative-work correction may brake within brake authority.
- Use a dead zone and a decay half-life so a one-tick prediction error does not oscillate.
- If the residual is a large discontinuity (landing, step edge, wall, teleport), do not correct; release anchors, clear the ledger, and fall back.
- A speculative contact that is not confirmed is not force-filled; its ramp stops, the speculative anchor releases, and the event is recorded as a speculative miss or hole.

### Ledger

`MotionLedger` gains prediction fields in a versioned contract extension:

| Field | Meaning |
|---|---|
| `PredictionFlags` | Predicted, fallback, phase uncertain, anchor uncertain, correction clipped |
| `PredictedAnchorError` | Per-channel anchor distance between prediction and actual, in the position quantum |
| `PoseCorrection` | Applied pose offset, bounded |
| `ContactCorrection` | Correction carried into the next step, bounded |
| `PredictionAge` | Ticks since the last actual report used for prediction; 0 in steady state |
| `PredictionDebtImpulse` | Predicted minus actual impulse, per limb |
| `PredictionDebtEnergy` | Predicted minus actual energy, bounded |
| `AppliedPlanId` / `ProposedPlanId` | Committed plan used by the prediction and the draft produced this tick |
| `PlanValidFrom/To`, `PlanLeaseTicks` | Validity and lease of the applied plan |
| `ContactState[L]` | `Confirmed`, `PlanConfirmedSpeculative`, or `UnpredictedTransition` |
| `ContactHole` records | Rate, per-event impulse and duration, and reason for unpredicted transitions |
| `DisplayRootResidual` | Display-only offset and cumulative per-plant ledger; never canonical |
| `PhaseEpoch` / `FieldEpoch` | Phase and field versions used by the prediction |

The existing `MotionLedger` fields stay; the extension is additive and versioned. Replay includes all fields above, including the display residual.

## Invariants

| # | Invariant |
|---|---|
| L1 | Prediction is a pure function of explicit inputs; replay includes the predicted report and the correction. |
| L2 | The kernel remains the only writer of the canonical state. Prediction and correction never write position, velocity, or facing directly. |
| L3 | Predicted support/tangential impulse is capped; a speculative normal ramp stays within the plan/impulse cap; prediction debt is recorded and repaid/clipped within the authority/positive-energy budget; prediction cannot add net positive work. |
| L4 | A prediction failure is observable and falls back to the last actual report; it is never silent. |
| L5 | Kernel contact/force is authoritative and the animation phase/plan is a proposal. Prediction preserves, speculates only from the committed plan, or falls back; it does not invent an unplanned contact or veto a valid contact. |
| L6 | Pose correction is bounded and is applied before the shape snapshot and render, never after. Display-root residual is separate from canonical state and bounded per tick and per plant. |
| L7 | Same inputs, same prediction decisions, and same actual report produce the same state hash. |
| L8 | A plan draft never affects the current tick; a refresh keeps `PlanId`/`PhaseEpoch` and releases no anchors; a committed change releases only the changed anchors. |

## Acceptance

| Area | Check |
|---|---|
| Contact-input age | The kernel's support input is current-tick only in steady support with `SnapshotAge = 0`; plan-confirmed speculative and leased channels are labeled, and the fallback path reports age 1 |
| Plan timing | Tick `N` executes only the plan committed on the last `ReplanTick` (or a carried/extended lease); a draft never affects `N`; a `LeaseTick` has `ProposedPlanId = 0` |
| Plan refresh | Refresh on a `ReplanTick` keeps `PlanId`/`PhaseEpoch`, extends validity, releases no anchors, and does not trigger fallback. A `LeaseTick` only carries/extends, with no commit |
| Contact holes | Hole rate, maximum hole impulse, and maximum hole duration are reported per scenario against declared thresholds; every hole has a record |
| Prediction error | Anchor error, phase error, plane error, and speculative-ramp error distributions over flat, slope, stair, turn, and stop scenarios |
| Correction stability | No oscillation; correction decays; no net positive energy gain; no foot snap beyond the threshold |
| Physical quality | Absolute anchor slip, penetration, floating, joint step, foot world velocity, and display-root residual do not regress against the latched baseline |
| Latency | Input-to-first-acceleration tick and input-to-visible-response do not regress; the predicted path should remove one tick of contact staleness |
| Failure | First tick, teleport, rollback, phase change, contact loss, stale report, plan expiry, low tick rate, and 20/60/64/128 tps |
| LOD lease | 30/15 Hz pose LOD keeps the applied plan valid for the declared lease; the fallback stays within the declared prediction budget; `SnapshotAge` is 0 only where a current probe exists |
| Determinism | Replay and state-hash identity with prediction enabled and disabled; replay includes plan slot, field epoch, skeleton id, and display residual |
| Cost | Predictor and correction cost per tick, including the optional probe pass |

The comparison baseline is the current latched pipeline with the same probes and the same assets. A prediction that improves latency but regresses foot contact is rejected. The baseline's borrowed display grounding and `--rm` path are not acceptance evidence.

## Roadmap

| Phase | Change | Default |
|---|---|---|
| 0 | Current one-tick latch | On |
| 1 | Predicted report, validity mask, fallback; no correction | Off until probes pass |
| 2 | Same-frame pose correction and bounded next-step contact correction | Off until phase 1 passes |
| 3 | Predicted contact snapshot or pre-step probe | Only if the budget allows |
| 4 | Remove the latch from the kernel-authority path; keep it for compatibility and fallback | Target |

Each phase is behind a configuration flag. The latch remains the fallback for the lifetime of the contract.

## Non-goals

- Predicting an unplanned contact, landing, phase change, or collision. A contact is predicted only when the committed plan already contains it; every other transition is an `UnpredictedTransition`.
- Predicting more than one tick of report. A plan has a horizon, but the predictor predicts the current report only; a plan lease preserves a committed schedule and is not a multi-tick force prediction.
- Replacing the fixed tick or the deterministic schedule.
- Removing the causal delay between input and displacement. A physical step still advances the body before the pose; the target removes the stale contact decision, not the step itself.
- Treating the borrowed display grounding or `--rm` root-motion path as an authority, replay, or acceptance path.

## Related documents

- [Coupling](Coupling.md): current latch, scheduler, ledger.
- [Frame pipeline](FramePipeline.md): current stage order.
- [Positioning](Positioning.md): claim status.
- [Motion adaptation](MotionAdaptation.md): the animation layer that consumes the predicted query.
