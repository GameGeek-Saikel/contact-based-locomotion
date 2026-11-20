# Latency

The reference pipeline latches the animation report for one tick. This page states the problem, the current implementation, and the target predictor-corrector design. The target is a design contract, not an implemented result.

## The problem

At 60 Hz one tick is 16.7 ms. The current order is:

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

## What is implemented

| Item | Current behavior |
|---|---|
| `CouplingScheduler::Serve` | Returns the most recent latched report; tick N reads report N-1 |
| `CouplingScheduler::Latch` | Publishes report N to tick N+1 |
| `MotionReport` | Per-channel phase, anchor, planted point, normal, ground offset, blend, slip; root delta; quality flags |
| Contact snapshot | Published by the host at the end of tick N; the kernel reads snapshot N-1 |
| Failure handling | First tick serves zero; a stale report releases anchors and the kernel uses its own contacts |
| Measurement | `--trace-coupling` prints the served report and ledger; probes assert latch semantics |

The contract layout is frozen. Prediction cannot be smuggled into the existing `MotionReport` fields without a versioned extension.

## Target schedule

```text
tick N
  1. Input, intent, authority
  2. Predict report N* from actual report N-1, state N-1, intent, tick delta
  3. Predict contact snapshot N* from snapshot N-1 and state N-1 (optional phase 3)
  4. Kernel.Step(state N-1, snapshot N*, report N*) -> state N
  5. MotionQuery N from state N
  6. Animation.Tick(query N) -> raw pose N, actual report N
  7. Reconcile(predicted N*, actual N):
       a. same-frame pose correction -> final pose N, before shape snapshot and render
       b. bounded contact/velocity correction carried into tick N+1
       c. ledger update, flags, fallback
  8. Publish contact snapshot N and actual report N for tick N+1
```

The kernel now consumes a **current-tick predicted report** instead of a stale actual report. The animation still runs after the kernel, because it needs state N to pose the body; the predictor fills the gap rather than reversing the pipeline. Reversing the order would pose the body from state N-1 and create a different one-tick lag.

## Prediction

The predictor is a pure function of explicit inputs. It does not read wall-clock time and does not depend on registration order.

### Inputs

- Actual report N-1: per-channel phase, anchor, planted point, support normal, ground offset, blend, quality flags.
- Canonical state N-1: position, velocity, facing, angular velocity.
- Current intent and authority: desired direction, speed, turn, support request.
- Tick delta and contact snapshot age.

### Outputs

- Predicted report N*: the same semantic fields as `MotionReport`.
- A per-channel validity mask: `Stable`, `Uncertain`, or `Fallback`.
- A prediction reason bit set for diagnostics: first tick, phase change, anchor release, teleport, stale input, contact count change, state discontinuity.

### Rules

| Channel state | Prediction | Validity |
|---|---|---|
| Support, anchor confirmed, same phase for at least two ticks | Keep the anchor fixed in world space; keep the support plane; advance a moving platform by its surface velocity | `Stable` |
| Support, phase just entered | Keep the last actual report for this channel; do not invent a new anchor | `Uncertain` |
| Swing | Keep the swing phase; do not use the anchor for propulsion; keep the last plane as a diagnostic only | `Stable` or `Uncertain` by phase age |
| Contact count changed, anchor released, or quality flag raised | No prediction for that channel; use the last actual report | `Fallback` |
| First tick, teleport, rollback, mode switch, or report older than one tick | No prediction for the whole report; use the existing latch and mark `PredictionFallback` | `Fallback` |

The predictor never invents a contact. A swing foot that is about to land stays swing until the animation reports support; the kernel does not pre-load it. A support foot that is about to lift stays support for the predicted tick unless the animation has already released it; the correction handles the one-tick error.

### Why the anchor is kept, not extrapolated

A planted foot should not move relative to the ground. Extrapolating the anchor from body velocity would predict the foot sliding, which is exactly the error the system is trying to remove. The correct prediction is: the anchor stays, the body moves. The support plane may move only when the host reports a moving platform. The planted point follows the support plane, not the body.

### Contact snapshot

The kernel also reads the host's contact snapshot, which is one tick old. Two options:

1. **Report-only prediction (phase 1).** Keep snapshot N-1 and predict only the report. The contact geometry is already the previous tick's; the report prediction fixes the support state. This is the smallest change.
2. **Snapshot prediction (phase 3).** Probe the predicted body position before the step, or advance the previous contacts by the predicted body delta, then re-probe after the step for the next tick. This adds one probe pass per tick and must be budgeted.

The target sequence uses option 2 only if the probe budget allows it. The report prediction is required; the snapshot prediction is an optimization.

## Correction

The actual report N is compared with the prediction N*. The residual is not thrown away, and it is not allowed to become a second displacement writer.

### Pose correction

The final pose is corrected before the shape snapshot and render:

- Foot anchor residual: move the planted foot to the actual anchor through the existing two-bone IK / pose offset path. The correction is bounded by the leg reach and the pose offset limit.
- Support plane residual: rotate the foot to the actual plane within the foot pitch limit.
- Phase residual: if the actual phase differs, release the anchor and let the swing pose recover; do not snap the foot across a step.
- If the residual exceeds `MaxPoseCorrectionMeters`, release the anchor, set a quality flag, and let the next tick's animation recover. A visible snap is worse than a small residual.

### Contact and velocity correction

The body has already advanced using the predicted contact. The correction is applied to the next step's contact input, not directly to the body:

- Adjust the next contact budget or support constraint by the residual, bounded by the same authority and energy budget as a normal step.
- Never add energy beyond `P dt`; a correction that would add energy is clipped and flagged.
- Use a dead zone and a decay half-life so a one-tick prediction error does not oscillate.
- If the residual is a large discontinuity (landing, step edge, wall, teleport), do not correct; release anchors, clear the ledger, and fall back.

### Ledger

`MotionLedger` gains prediction fields in a versioned contract extension:

| Field | Meaning |
|---|---|
| `PredictionFlags` | Predicted, fallback, phase uncertain, anchor uncertain, correction clipped |
| `PredictedAnchorError` | Per-channel anchor distance between prediction and actual, in the position quantum |
| `PoseCorrection` | Applied pose offset, bounded |
| `ContactCorrection` | Correction carried into the next step, bounded |
| `PredictionAge` | Ticks since the last actual report used for prediction; 0 in steady state |

The existing `MotionLedger` fields stay; the extension is additive and versioned.

## Invariants

| # | Invariant |
|---|---|
| L1 | Prediction is a pure function of explicit inputs; replay includes the predicted report and the correction. |
| L2 | The kernel remains the only writer of the canonical state. Prediction and correction never write position, velocity, or facing directly. |
| L3 | Prediction cannot add energy; any velocity correction passes the authority and energy budget. |
| L4 | A prediction failure is observable and falls back to the last actual report; it is never silent. |
| L5 | The animation report remains the only source of support phase and anchors. Prediction preserves or falls back; it does not invent contact. |
| L6 | Pose correction is bounded and is applied before the shape snapshot and render, never after. |
| L7 | Same inputs, same prediction decisions, and same actual report produce the same state hash. |

## Acceptance

| Area | Check |
|---|---|
| Contact-input age | The kernel's support input is predicted current-tick in steady state, not one tick old; the fallback path reports age 1 |
| Prediction error | Anchor error, phase error, and plane error distributions over flat, slope, stair, turn, and stop scenarios |
| Correction stability | No oscillation; correction decays; no energy gain; no foot snap beyond the threshold |
| Physical quality | Absolute anchor slip, penetration, floating, joint step, and foot world velocity do not regress against the latched baseline |
| Latency | Input-to-first-acceleration tick and input-to-visible-response do not regress; the predicted path should remove one tick of contact staleness |
| Failure | First tick, teleport, rollback, phase change, contact loss, stale report, low tick rate, and 20/60/64/128 tps |
| Determinism | Replay and state-hash identity with prediction enabled and disabled |
| Cost | Predictor and correction cost per tick, including the optional probe pass |

The comparison baseline is the current latched pipeline with the same probes and the same assets. A prediction that improves latency but regresses foot contact is rejected.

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

- Predicting a phase change, a new contact, a landing, or a collision. Those are discontinuities; the fallback and correction handle them.
- Predicting more than one tick. A two-tick prediction would hide larger errors and is outside the target.
- Replacing the fixed tick or the deterministic schedule.
- Removing the causal delay between input and displacement. A physical step still advances the body before the pose; the target removes the stale contact decision, not the step itself.

## Related documents

- [Coupling](Coupling.md): current latch, scheduler, ledger.
- [Frame pipeline](FramePipeline.md): current stage order.
- [Positioning](Positioning.md): claim status.
- [Motion adaptation](MotionAdaptation.md): the animation layer that consumes the predicted query.
