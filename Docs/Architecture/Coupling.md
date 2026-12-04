# Coupling

The coupling layer connects the kernel and the PCMF. It owns the typed contract, the tick order, the directive slot,
prediction, correction, and the ledgers. It writes neither body state nor pose.

## Contract ownership

| Item | Owner | Where |
|---|---|---|
| Contract definition | Coupling | `Cbl/Coupling/MotionData.h`, `Contract.h` |
| Downlink query | Kernel | `MotionQuery` |
| Uplink report | Animation | `MotionReport` |
| Directive slot and lease | Coupling | `MotionScheduler` |
| Prediction and correction | Coupling | `MotionScheduler` |
| Motion ledger | Coupling | `MotionLedgerState` |
| Display-root residual | Display stage | `MotionReport.DisplayRoot`; ledger in the coupling |

## Authority modes

| Mode | Body state | Animation role | Correction |
|---|---|---|---|
| `Kernel` | Kernel | Pose only | Bounded pose offset, no root motion |
| `Blended` | Kernel | Pose and bounded correction | Filtered pose offset |
| `Decoupled` | Kernel | Pose and diagnostics | None |
| `Coupled` | Kernel, or an explicit consumer of a bounded root request | Pose plus a bounded root request | Explicit consumer only; refused without one |

In `Kernel`, `Blended`, and `Decoupled`, the kernel is the only body-state writer. `Kernel` and `Blended` apply the
residual as a pose offset before the shape snapshot; `Blended` filters it. `Decoupled` reads the pose and diagnostics
and applies no correction. `Coupled` publishes a bounded root request to an explicit consumer; without a registered
consumer the mode is refused and the previous mode stays. A switch uses hysteresis and writes one mode and one epoch.

## Timeline

```text
tick N
  input -> InputSnapshot -> MotionIntent
  Coupling.BeginTick -> tick kind, applied directive
  Coupling.Predict -> PredictedReport N*
  Kernel.Step -> state N, plants, energy ledger
  MotionQuery N = state N + contact + applied directive + plant records
  Animation.Evaluate -> pose N, report N, proposed directive N+1
  Coupling.Reconcile -> pose correction, contact correction, debt, holes
  Coupling.CommitDirective (ReplanTick) or CarryLease (LeaseTick)
  snapshot N = pose, tick kind, directive slot, display residual
```

The kernel consumes a committed directive and no predicted value. The animation runs after the kernel because it needs
state N; the predictor fills the report gap for the animation, the correction, and the ledgers. A proposal made at N
cannot affect tick N.

| Data | Latency |
|---|---|
| Applied directive | 0 ticks; applied at N when `PlanValidFrom <= N < PlanValidTo`, committed at the last replan tick, or leased |
| Predicted report | 0 ticks; corrected after the pose is evaluated |
| Actual report | 0 ticks; used by correction and the next proposal |
| Proposed directive for N+1 | produced at N, committed at the end of N, applied at N+1 |
| Lease extension | one tick; no proposal and no commit |
| `MotionQuery` and display residual | 0 ticks; replay-recorded |

## Directive slot and lease

Two slots share one `DriveDirective` layout: the proposal the PCMF produces and the committed directive the kernel
applies. A flag distinguishes them; only `Committed` is executable. The coupling is the sole committer.

- **`ReplanTick`**: the PCMF proposes N+1. The coupling validates the proposal against the corrected report and
  commits it atomically at the tick boundary. A refresh keeps the plan id and the phase epoch and releases no anchors.
  A change assigns a new plan id and phase epoch and releases anchors only for limbs whose support schedule, foothold,
  contact index, or release tick changed.
- **`LeaseTick`**: no proposal and no commit; `ProposedDirectiveId = 0`. The committed lease is carried, or its
  `PlanValidTo` and `LeaseTicks` increment together under `LeaseExtended`, up to `MaxLeaseTicks`.
- `LeaseRemaining = PlanValidTo - N`; at zero without a new commit the directive expires, anchors release, and the
  predictor falls back.
- Every tick records the tick kind; replay restores both slots, the lease, and the tick kind. A proposal never replaces
  a valid committed directive.

## Pose correction and display-root ledger

```text
visible_root = canonical_body_proxy + PoseCorrection + DisplayRootResidual
```

`PoseCorrection` is the bounded offset built from the anchor residual; its root part is reported separately as
`PoseRootOffset`. The correction is bounded and, in `Blended`, filtered by a dead band and a decay. It is applied before
the shape snapshot, capped per tick and per plant, and recorded in the motion ledger with the per-limb anchor error. It
never enters canonical position, velocity, or facing.

`DisplayRootResidual` is display-only. It is applied after the pose correction, accumulated per tick and per plant in
one ledger, clamped and flagged at its cap, and never read by the kernel, the query, support, contact, or anchors.
Replay restores it; a teleport or rollback clears it.

`RootDelta` and `RootDeltaYaw` are canonical only. No component adds `PoseCorrection` or `DisplayRootResidual` back
into canonical state.

## What the layer may and may not write

| May write | May not write |
|---|---|
| The directive slot: propose, commit, refresh, change, carry, or extend a lease | Canonical position, velocity, facing, or height |
| `TickKind`, applied and proposed directive ids, mode and epoch | Kernel contact, load, friction, or collision state |
| The predicted report, correction ledger, debt and repayment, contact holes | Pose joints, anchors, or query physical fields |
| Bounded requests: pose offset, next-step contact correction, anchor release | The display residual value; it records the ledger only |
| The applied-directive view of the query | Net positive work, a body write, or a silent bypass |

A correction that would add positive work is clipped and flagged. A correction that exceeds its cap is clipped and
flagged. A large discontinuity releases anchors, clears the ledger, and falls back instead of snapping the body.

## Uplink and downlink

| Direction | Producer | Content | Coupling duty |
|---|---|---|---|
| Downlink `MotionQuery` | Kernel | Body state, intent, plant records, support and contact, applied directive, environment | Validate, resolve the tick kind, attach the applied directive, transport; never edit a physical field |
| Uplink `MotionReport` | Animation | Pose, phase, per-limb echo, anchors, proposed directive, travel, display residual, quality flags | Validate, predict before, reconcile after, commit the proposal, record the ledger |
| `PredictedReport` | Coupling | Per-limb contact state, anchor or foothold, plane and frame id, phase and confidence, directive id and epoch, validity, reason | Strict subset; no pose, travel, slip, impulse, display, energy, or angular data |
| Correction | Coupling | Pose offset, `ContactCorrection`, debt and repayment, holes | Pose offset same tick; contact correction next tick; replay-recorded |

The PCMF never commits. A proposal becomes executable only through the coupling commit; the kernel never sees a
proposal. A predicted contact exists only when the committed directive contains it; a transition outside the directive
is an `UnpredictedTransition` with a recorded hole.

## Degradation

| Case | Behavior |
|---|---|
| Stale report | Use the last actual report, release anchors, flag |
| Directive expiry | Release anchors, fall back, request a replan |
| Teleport or rollback | Clear the ledger, residual, and anchors; reseed prediction |
| Mode switch | Release anchors, reseed prediction, keep canonical state |
| Invalid proposal | Reject it; keep the committed directive |
| Display cap | Clamp, flag, keep canonical state unchanged |
| No consumer in `Coupled` | Refuse the mode; stay in the previous mode |

## Related documents

- [Motion contract](Contract.md): fields, units, capacities, validation, determinism.
- [Frame pipeline](FramePipeline.md): the normative tick order.
- [Contact plan](ContactPlan.md): planner rules, refresh, and change.
- [Latency](Latency.md): prediction validity and correction limits.
- [Kernel](Kernel.md), [Drive model](DriveModel.md): the body half.
- [Claim boundary](ClaimBoundary.md): which channels are physical.
