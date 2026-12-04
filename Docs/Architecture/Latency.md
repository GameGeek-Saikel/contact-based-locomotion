# Latency

The predictor-corrector gives the animation a current-tick contact report and corrects that report against the
one the pose produces.

The predictor and corrector run in the motion scheduler; this page defines their contract.

## The gap

Animation runs after the kernel, and its report describes the tick it has just posed, so at tick `N` the pose solve
still holds report `N-1`: the contact state, anchors, and phase of the previous tick. The kernel does not need a
predicted report. A plant exists only when the kernel's own probe confirms it, so the drive never waits for one,
and prediction cannot move the body. The pose solve does need a report, because a foot that is planted now has to
be placed as planted now.

The predictor derives report `N*` from report `N-1` and the applied plan and serves it to the animation before the
evaluation. The corrector compares `N*` with the actual report `N` after the pose. A one-tick latch remains the
reference path and the fallback for every channel; it is not a second predictor.

```text
17  query        state N and the contact the kernel confirmed
18  predict      report N* for the animation, from report N-1 and the applied plan
19  animation    pattern, field weights, pose N with report N*
20  report       pose, phase, anchors, plant report, slip
21  correct      report N* against report N; pose correction, debt, holes
```

See [Frame pipeline](FramePipeline.md) for the full tick order and [Coupling](Coupling.md) for the scheduler.

## Prediction

The predictor is a pure function of explicit inputs; it reads no wall clock and does not depend on registration
order.

**Inputs.** Actual report `N-1` (per-limb contact state, anchor, plant id, support plane, proposed phase and
confidence, applied plan id and epoch); the query for `N` (state, confirmed contact, support planes,
`SnapshotAge`); intent `N`; the applied plan with its validity interval and lease.

**Outputs.** `PredictedReport N*`, a strict subset of the report: per-limb contact state, anchor or planned
foothold, support plane and contact-frame id, phase and confidence, applied plan id and epoch, validity mask, and
reason bits. It carries no pose, travel, slip, force, display, hole, energy, or angular data, and the
`PreContactImpulse` request is separate. The predictor never predicts the drive: the remaining impulse and the enable
switch belong to the kernel's plant ledger, and the transition brake is a body-level kernel term the predictor does not carry.

### Validity

A channel is predicted only when every gate holds:

- the plan is committed and `PlanValidFrom <= N < PlanValidTo`; a draft, an expired plan, or a rejected plan
  fails;
- the plan holds a plant for that limb whose window covers `N`, and `N` lies inside the phase window derived from
  the binding's stance window;
- the anchor or planned foothold is valid: on the support plane, inside reach, and not released;
- the phase confidence passes the gate, `AppliedPlanId` and `PhaseEpoch` match, and a zero-age claim also needs
  `SnapshotAge = 0`; an old snapshot is never relabelled as current.

A channel that fails a gate falls back to the last actual report and is flagged. Support the plan expects and the
kernel does not confirm becomes a hole, never a silent contact.

### Contact states

| State | Condition | Prediction |
|---|---|---|
| `Confirmed` | the kernel confirmed the plant, the anchor is unchanged, plan and phase held for two ticks, `SnapshotAge = 0` | keep the anchor fixed in world space, keep the support plane, advance a moving platform by its surface velocity; `Stable`, current tick |
| `PlanConfirmedSpeculative` | the committed plan holds the plant, the phase window covers the tick, the planned foothold is valid, confidence passes | a bounded `PreContactImpulse` up to the planned limb load over the pre-contact window; the planned foothold is a speculative anchor; no propulsion and no confirmed anchor before the report confirms; `Stable` with the `Speculative` flag |
| `UnpredictedTransition` | a plant, release, or landing absent from the committed plan, or a failed gate | no predicted contact for the channel, last actual contact state, a contact-hole record; `Fallback` |

**Anchor.** A planted foot does not move relative to the ground, so the anchor stays and the body moves.
Extrapolating it from body velocity would predict the foot sliding, the error the corrector removes.

A swing foot stays swing unless the committed plan confirms the plant. On a pose tick skipped by LOD with a valid
lease, the plan and confirmed anchors stay and the channel is labelled `PlanLease`: a lease preserves a schedule
and does not confirm a contact. First tick, teleport, rollback, mode switch, stale report, plan expiry, or a
large discontinuity predicts nothing, releases the anchors, clears the ledger, and sets the fallback bit in
`PredictionFlags`.

## Pre-contact request and prediction debt

The request exists only for a plant the committed plan already contains. It is bounded by the planned limb load
and by the pre-contact window, adds no tangential propulsion, and confirms no anchor.

The pre-contact request feeds the plan and the debt ledger, not the integrator. It is a request in the plan block,
bounded by the plan's expected limb load; the amount taken is booked per limb as `PredictionDebt`. It is never a
drive impulse: horizontal velocity comes only from `J_brake + J_drive + J_gravity + J_forced`
([Drive model](DriveModel.md) section 13), and the request is not one of those terms.

Debt is an impulse per limb, in impulse quanta, repaid at `PredictionRepay` per tick over the repayment window
from the drive authority a normal tick already has. A request that cannot pay clips it and reports
`DebtUnrepaid`; debt is never repaid with hidden work. An unconfirmed request stops the ramp, releases the
speculative anchor, and records a speculative miss; a confirmed ramp is not a hole.

## Correction

The actual report `N` is compared with the prediction `N*`. The residual is kept, and it never becomes a second
displacement writer; the fields, flags, and caps are in [Motion contract](Contract.md).

### Pose correction

The final pose is corrected before the shape snapshot and the render.

- Anchor residual: move the planted foot to the actual anchor through the bounded pose-offset and two-bone IK
  path, limited by leg reach and the pose-offset cap.
- Support-plane residual: rotate the foot to the actual plane within the foot pitch limit.
- Phase residual: release the anchor and let the swing pose recover; never snap a foot across a step.
- A residual above the pose-correction cap: release the anchor, set a quality flag, and let the next tick
  recover; a visible snap is worse. `DisplayRootResidual` is applied after the correction, clamped per tick and
  per plant, and written to no canonical field, anchor, or query value.

### Contact correction

The body has already advanced on the contact the kernel confirmed, so the correction never re-runs the step. The
contact residual is sent to the next kernel step as a bounded input.

- It stays within the drive authority of a normal step; a correction that would add positive work is clipped and
  flagged. A braking correction needs no positive-work authority, so it is bounded by the stopping impulse alone.
- A dead zone and a decay half-life keep a one-tick error from oscillating; a large discontinuity (landing, step
  edge, wall, teleport) is not corrected: release the anchors, clear the ledger, and fall back.

## Contact holes

| Metric | Definition |
|---|---|
| Hole rate | stance-limb-ticks whose per-limb normal load is zero while the plan expects support and the channel is `UnpredictedTransition`, over total stance-limb-ticks in the scenario |
| Hole impulse | absolute difference between `ExpectedNormalImpulse` and the derived `NormalLoad · dt` over one hole event, in 1/65536 kg m/s quanta; the contract has no applied-normal-impulse channel, so the scheduler derives the applied impulse from the per-limb normal load |
| Hole duration | consecutive ticks in one hole event |

A hole record carries limb, start tick, duration, missing normal impulse, peak normal load, contact state,
and reason. Evaluation reports rate, maximum impulse, and maximum duration per scenario against thresholds
declared before the run; a plan without `ExpectedNormalImpulse` is invalid. No hole is silent, and a confirmed
pre-contact ramp is not one.

## Invariants

| # | Invariant |
|---|---|
| L1 | Prediction is a pure function of explicit inputs; replay records the predicted report, the request, the debt, the holes, and the correction. |
| L2 | The kernel is the only writer of horizontal position, horizontal velocity, and contact; the drive reads none of the prediction, and prediction and correction write no body state. |
| L3 | Prediction adds no drive and no transition brake; the pre-contact request is capped by the plan's limb load, booked as debt, and never an integrator term; debt is repaid within the drive authority and adds no net positive work. |
| L4 | A failed prediction falls back to the last actual report with a validity mask and a reason; no failure is silent. |
| L5 | Kernel contact and the achieved speed are authoritative and the phase is a proposal; prediction preserves a confirmed plant, speculates only from the committed plan, or falls back; it never invents an unplanned plant and never vetoes a loaded contact. |
| L6 | Pose correction is bounded and applied before the shape snapshot and the render; the display residual is separate and capped per tick and per plant. |
| L7 | The same inputs, the same prediction decisions, and the same actual report produce the same state hash. |
| L8 | A draft never affects the current tick; a refresh keeps `PlanId` and `PhaseEpoch` and releases no anchor; a committed change releases only the anchors whose support or foothold changed. |

## Acceptance

| Area | Check |
|---|---|
| Contact age | The predicted report is current-tick only for `Confirmed` with `SnapshotAge = 0`; speculative and leased channels are labelled; the fallback carries the last actual report. |
| Plan and debt | Tick `N` executes only the plan committed for `N`, `ProposedPlanId = 0` on a lease tick, and the applied pre-contact request is booked as `PredictionDebt` and repaid or clipped. |
| Quality and replay | Anchor slip, penetration, foot velocity, and display residual do not regress against the latched baseline; every hole has a record; replay is identical with prediction enabled and disabled. |

## Related documents

- [Frame pipeline](FramePipeline.md): stage order and data age.
- [Coupling](Coupling.md): scheduler, plan slots, ledger.
- [Contact plan](ContactPlan.md): plan, lease, and the pre-contact request.
- [Phase model](PhaseModel.md): the phase the prediction consumes.
- [Drive model](DriveModel.md): the impulse terms that reach the integrator.
- [Motion contract](Contract.md): predicted-report and correction fields.
