# Contact plan

The contact plan is the missing future schedule between the kernel trajectory and the PCMF contact solve. It selects footholds, support windows, and a per-limb contact schedule for a short horizon. The trajectory alone is not enough: stairs and rough ground need a chosen foothold, and the kernel's contact input needs a plan that is valid before the impulse.

## Inputs

| Input | Source | Content |
|---|---|---|
| Body trajectory | Kernel query v2 | Reachable samples, velocity/facing, saturation flags |
| Support geometry | Kernel query v2 | Support planes, normals, confidence, surface velocity |
| Height field window | Kernel query v2 | Local heights/footprints/step edges in a bounded window |
| Phase/pattern | Phase model + PCMF | Selected contact pattern, windows, offsets, phase epoch |
| Morphology profile | Field/asset | Limb count, reach, foot frame, step/slip scale |
| Contact confidence | Kernel/plan | Per-sample confidence and invalid flags |
| Field/topology | Field asset | `FieldEpoch`, `SkeletonId`, topology/retarget map |

## Output

`ContactPlan` for horizon `H` (for example 20-40 ticks):

| Field | Meaning |
|---|---|
| `PlanId` | Monotonic id assigned at draft creation; retained through commit |
| `TickKind` | `Replan` (draft/commit) or `Lease` (no draft/commit) |
| `PlanState` | `Draft` or `Committed`; only `Committed` is executable |
| `PlanValidFrom/To` | Tick interval `[from, to)` in which the committed plan may be applied |
| `PlanLeaseTicks` | Total lease duration; `LeaseRemaining` counts down to expiry |
| `CommitTick` | Tick that promoted the draft; empty for a draft |
| `PatternId` | Discrete contact pattern used |
| `LimbPlan[L]` | Per limb: plant/release ticks, candidate foothold, chosen foothold, support plane id, contact frame ids, confidence, swing clearance |
| `SupportSchedule[H]` | Per tick: support mask, double-support/flight state |
| `FootholdCandidates[L][K]` | Candidate points, normals, score, validity |
| `ContactFrame[P]` | Per sole point: frame id, plane id, sole-point index, point, normal, gradient |
| `ExpectedNormalImpulse[L][H]` | Per planned stance limb/tick, from gravity/duty/load share; used for hole impulse |
| `ExpectedLoadShare[L][H]` | Per planned stance limb/tick, sums to 1 per tick |
| `PreContactImpulse[L]` | Bounded pre-contact request for a plan-confirmed plant; consumed by the kernel |
| `PlanFlags` | Saturated, no-candidate, low-confidence, refresh, fallback |

The plan is a **proposal** until it is committed. The kernel confirms contact from geometry/load; the plan cannot invent support. A plan failure falls back to the last valid committed plan or to the current kernel contact, with reduced confidence.

## Plan lifecycle

The planner and kernel use two slots:

| Slot | Producer | Consumer | Authority |
|---|---|---|---|
| `PlanDraft` | PCMF after query `N` on a `ReplanTick` | Validation and coupling commit | None; not executable |
| `CommittedPlan` | Coupling layer at the end of tick `N`, after correction | Kernel and predictor at `N+1` and later | Executable in `[PlanValidFrom, PlanValidTo)` |

Plan ticks have two kinds. A **`ReplanTick`** is a PCMF evaluation tick on which the PCMF drafts `N+1` and the coupling layer commits after correction. A **`LeaseTick`** is any other tick in a committed plan's lease: there is no new draft and no commit, only the committed lease is carried or extended. On a replan tick, the plan for `N` was committed at the end of `N-1` (new plan or refresh); a draft created from query `N` is for `N+1` and cannot affect tick `N`. On an LOD-skipped pose tick, no draft or commit occurs and the lease carries the last committed plan.

Timing:

1. Before the kernel step, the contact program resolves `AppliedPlanId` from the committed slot. The plan must satisfy `PlanValidFrom <= N < PlanValidTo`.
2. The kernel steps with that plan and writes state `N`.
3. On a `ReplanTick`, the PCMF evaluates query `N` and drafts `N+1` with `PlanValidFrom = N+1`, `PlanValidTo = N+1 + H`, and a lease at least as long as the horizon. On a `LeaseTick`, step 3 is skipped.
4. On a `ReplanTick`, the PCMF validates the draft: support points exist for every planned stance tick, footholds are reachable, no penetration or step-height violation, phase windows agree, `SkeletonId` and `FieldEpoch` match, and no contact is invented. On a `LeaseTick`, only the existing lease is validated for validity.
5. On a `ReplanTick`, the coupling layer validates the draft again against the corrected report, then commits atomically at the tick boundary: the new plan, or a refresh when the support decisions are unchanged. On a `LeaseTick`, the coupling carries the lease and may extend both `PlanValidTo` and `PlanLeaseTicks` by one tick under `LeaseExtended`, up to `MaxLeaseTicks`; it creates no draft and performs no commit. The PCMF never commits.
6. `AppliedPlanId` names the plan in force. `ProposedPlanId` names the draft for `N+1` on a `ReplanTick`, equals `AppliedPlanId` on a refresh, and is `0` on a `LeaseTick` because there is no draft.

Every `ReplanTick` commits the plan for the next tick through the coupling layer. A `LeaseTick` does not commit: it carries the committed lease, or extends `PlanValidTo`/`PlanLeaseTicks` by one tick without changing `PlanId`, `PlanValidFrom`, support schedule, or anchors. A plan that reaches `PlanValidTo` without a replan is expired and falls back. `LeaseRemaining = PlanValidTo - N`; at zero, the channel falls back if no new commit exists. A `LeaseExtended` increments `PlanValidTo` and `PlanLeaseTicks` together, so the lease duration and validity stay consistent. `MaxLeaseTicks` is the global lease cap `H_plan = 64` ticks, not the tier replan interval. The tier cadence (4/8/16 ticks near/mid/far) controls when a `ReplanTick` occurs; `LeaseExtended` may increase both validity and lease up to the global cap. A lease preserves the schedule; it does not confirm a new contact or release anchors.

Replay records the tick kind for every tick: `TickKind = Replan` with the draft/commit record, or `TickKind = Lease` with `LeaseExtended`/`LeaseRemaining` and `ProposedPlanId = 0`. Both kinds record `AppliedPlanId`, `PlanValidFrom/To`, and the release/anchor state.

### Refresh and change

A **refresh** re-evaluates the remaining committed schedule and finds the same support decisions for the overlapping valid ticks. A refresh keeps `PlanId`, extends `PlanValidTo`, does not increment `PhaseEpoch`, does not trigger predictor fallback, and does not release anchors.

A **change** alters a support decision in an applied tick: a plant/release tick, support mask, chosen foothold, or contact frame. A change requires a new draft and a coupling commit. It increments `PlanId` and `PhaseEpoch` at the commit boundary. Among plan events, only a committed change releases anchors, and only for limbs whose support schedule, foothold, or frame changed; other anchored limbs keep their anchors. Expiry or an invalid plan is a failure, not a refresh, and releases the held anchors.

The anchor-release event is reported at the commit boundary with the old and new `PlanId`, the affected limbs, and `Reason = PlanChanged`.

## Planner

1. Extend the reachable trajectory and the selected contact pattern over the horizon.
2. Generate candidate footholds around the nominal landing point: project the swing target onto the height field/support plane, search a small window, reject slopes/edges beyond the profile, score by reach, support area, step height, and continuity.
3. Select a foothold per limb with hysteresis (prefer the previous/current candidate; change only on a validity/support change).
4. Build the support schedule from the contact windows and the selected footholds; mark double support/flight/landing.
5. Validate: every stance limb has a support point/contact frame; no foot target outside reach; no penetration; step height within profile; no teleport; phase windows and skeleton/field epochs agree.
6. Emit the draft with confidence and flags; the coupling layer commits it at the tick boundary only after validation and correction.

The planner is deterministic: fixed candidate ordering, fixed score tie-break (lower index), no wall clock, and a fixed horizon. A draft that fails validation is reported and discarded; it never replaces a valid committed plan.

### Planner cadence and resampling

The plan horizon is 20-40 ticks (64-tick contract capacity). The planner does not need to run every tick:

| Tier | Replan cadence (`ReplanTick`; other ticks are `LeaseTick`) | Candidate/probe budget |
|---|---|---|
| Near | every 4 ticks (15 Hz) | K=4 candidates per limb; 1 height query and 1 support confirmation per candidate |
| Mid | every 8 ticks | K=3; 1 height query per candidate; support confirmation on the chosen point |
| Far | every 16 ticks | K=2; chosen-point height query only |

Between replans, every `LeaseTick` carries or extends the committed lease; no draft or commit occurs. The height-field resolution is 2 cm near and 5 cm mid/far; a candidate footprint smaller than one cell is rejected. The reachable trajectory is resampled across the plan horizon at `max(1 tick, half the plant interval)`, then re-integrated with the actual contact schedule so a 0.2 s sample is not the only input to a sprint footfall.

These are planning references, not hard gates. The planner cost line is in [Performance budget](../Reference/PerformanceBudget.md).

## Coupling with the kernel and predictor

- The kernel query carries the height-field window, support planes, contact frames, `FieldEpoch`, and `SkeletonId`; the PCMF planner consumes them.
- The PCMF report carries the draft id, validity, per-limb windows/footholds, contact frames, and confidence. The committed slot is the only plan the predictor may use.
- The predictor uses a support channel only when the committed plan is valid for that tick, the phase window contains the tick, and the anchor or planned foothold passes the contact-state/confidence gate. Otherwise it falls back; an unpredicted transition records a contact hole instead of being predicted.
- The kernel's actual contact/force remains authoritative. A plan that disagrees with a loaded contact is rejected for that limb and reported.
- A committed change increments `PlanId` and `PhaseEpoch`; anchors release only for the changed limbs and are reconciled by a bounded pose correction, not a snap.
- A refresh keeps the id and epoch; it extends validity and leaves anchors untouched.
- A plan lease keeps the applied plan valid across LOD-skipped pose ticks; the predictor labels a leased channel instead of claiming a fresh confirmation.

## Terrain and morphology

Flat/slope: project onto the support plane with a small candidate window. Stairs: candidates on the tread, reject the riser, set swing clearance and foot pitch. Rough: height-field candidates with support-area score; reject unsupported/penetrating points. Moving platform: add surface velocity to the chosen foothold. Non-humanoid: per-limb reach/foot frame from the morphology profile; no species branch.

## Failure and degradation

| Case | Behavior |
|---|---|
| No candidate | Keep the last valid foothold/plan; mark low confidence; swing may shorten; no invented support |
| Plan invalid (reach/penetration/step) | Reject the draft; keep the applied plan if still valid; report |
| Contact transition predicted from the committed plan but unconfirmed | Bounded pre-contact ramp within the plan/impulse cap; book prediction debt; if the transition persists, record a contact hole |
| Contact transition not in the committed plan | `UnpredictedTransition`: no predicted force; record a contact hole with rate, impulse, and duration |
| Height field missing | Use support planes; lower confidence; no step-height invention |
| Teleport/rollback/mode switch | Invalidate plan; new plan id; clear anchors |
| Plan lease expires with no refresh | Release anchors; fall back to last confirmed contact; report |
| Budget exceeded | Reduce horizon/candidate count; keep the current plan; no wall-clock decision |

## Contract fields

`ContactPlanV2` carries `PlanId`, `PlanState`, `TickKind`, `PlanValidFrom/To`, `PlanLeaseTicks`, `LeaseRemaining`, `MaxLeaseTicks`, `CommitTick`, `AppliedPlanId`, `ProposedPlanId`, `PatternId`, `PhaseEpoch`, per-limb windows/footholds/confidence, support schedule, contact frames, flags, and candidate count. It is fixed-capacity; overflow rejects the plan, not silently truncates support. The plan is validated for finite values, reach, normal, support area, and step height before use.

`PlanDraft` and `CommittedPlan` share the same layout; `PlanState` distinguishes them. `PlanId` is assigned at draft creation and retained if the draft is committed. A rejected draft is never applied and does not change `AppliedPlanId`.

## Acceptance

- Tick `N` executes only a `CommittedPlan` with `PlanValidFrom <= N < PlanValidTo`; a draft never affects the current tick.
- A refresh keeps `PlanId` and `PhaseEpoch`, extends validity, and releases no anchors.
- A committed change increments `PlanId`/`PhaseEpoch` and releases only anchors for limbs whose support/foothold changed.
- A plan lease keeps the applied plan through LOD-skipped pose ticks.
- Every stance tick in a validated plan has a support point/contact frame; no stance without a plan/confirmation.
- Stair/rough tests show chosen footholds (not only a projected plane) and bounded slip/penetration.
- A plan failure falls back without a teleport or a fabricated contact.
- Contact holes are recorded with rate, impulse (`|ExpectedNormalImpulse - AppliedNormalImpulse|`), and duration; a plan-confirmed pre-contact request is not a predicted force and is not counted as an absolute hole.
- Same query/plan inputs/decision record produce the same plan.
- Lease expiry: a plan at `PlanValidTo` without a replan falls back; `LeaseExtended` increments both validity and lease; extension beyond `MaxLeaseTicks` is rejected.

## Related documents

- [Phase model](PhaseModel.md): windows/pattern.
- [Latency](Latency.md): prediction validity at transitions.
- [Motion adaptation](MotionAdaptation.md): field/solve and terrain.
- [Contract v2](ContractV2.md): plan fields/capacity.
