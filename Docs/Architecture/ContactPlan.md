# Contact plan

The contact plan is the animation layer's short-horizon proposal for support: which limbs are planned in contact,
where each foothold lands, and when a planned support span should release. The coupling layer commits it; the kernel
confirms contact and owns every physical quantity.

The plan carries no drive impulse and writes no body state. It supplies one input to the plant, the per-limb release tick, and it never reads or writes the plant counters. The drive itself is defined in [Drive model](DriveModel.md); this page defines only the plan that feeds it.

## 1. What the plan may decide

The plan may decide four things: the support mask for each horizon tick, the planned support span for each limb, the chosen foothold on an existing support plane, and the expected load and bounded pre-contact request for that schedule. Everything else is read from the query, owned by another layer, or derived by the kernel.

| May decide | Field | Limit |
|---|---|---|
| Which limbs are planned in support per tick | `SupportSchedule[H_plan]` | One bit per limb; no fractional contact |
| Planned plant and release span per limb | `LimbPlan[L].PlantTick`, `ReleaseTick` | A schedule, not a confirmed plant |
| Chosen foothold and support plane | `LimbPlan[L].Foothold`, `SupportPlaneId` | One point on a plane that exists in the query |
| Expected load and pre-contact request | `ExpectedNormalImpulse[L][H]`, `ExpectedLoadShare[L][H]`, `PreContactImpulse[L]` | Derived from gravity and duty; request only |

The plan makes none of these decisions:

| Not a plan decision | Owner |
|---|---|
| Whether contact is loaded, its normal load, and its friction | Kernel contact solve |
| Drive impulse, signed curve, remaining impulse, and speed | Kernel; values come from the profile blend and project tuning |
| Phase rate | Phase update, from the achieved speed and the binding stride |
| Anchor point, slip, and anchor release | PCMF solve |
| Commit and application of the plan | Coupling layer; the PCMF never commits |
| Body position, velocity, height, or facing | Kernel |

The plan is a proposal until it is committed. The kernel's confirmed contact always wins over the schedule; the kernel keeps its contact and the mismatch is reported, and the plan never invents a support point.

## 2. Foothold candidates

The planner projects a nominal landing point onto the support plane, then scores a small deterministic lattice around it. The default budget is `K = 4` candidates per limb.

| Step | Rule |
|---|---|
| Nominal point | Support plane point plus velocity lead, lateral stance offset, and a small fore/aft stagger |
| Lattice | Nominal, lateral positive, lateral negative, forward offset |
| Projection | Each candidate is projected back onto the support plane |
| Validity | Finite, within the support height range plus the step height, and within limb reach |
| Score | `1000 - 100 * offset - 10 * abs(dz)`; highest score wins, first index breaks a tie |
| No candidate | Carry the last valid foothold projected onto the plane, otherwise the nominal point; set `Saturated` and `LowConfidence` |
| No support plane | Set `NoCandidate`; the draft is rejected |

A carried foothold is still a point on a real support plane; it is not an invented support. The plan stores the chosen point and the support plane id. It does not copy transient contact-frame ids, because those indices belong to the query tick and can change before the plan is applied.

## 3. Support schedule

`SupportSchedule` is a bitmask per horizon tick. The mask samples the selected pattern's contact window at each tick; the contact program and the pattern are the single producer of that window. The plan does not blend contact bits, does not set the phase rate, and does not decide which limbs the kernel confirms.

For every tick marked as stance, the plan carries a positive `ExpectedNormalImpulse` and a `ExpectedLoadShare` that sums to one across the stance limbs. The planner splits the share evenly with an integer remainder, and derives the expected normal impulse from `m * g * dt * share`, with a floor of one impulse quantum. These arrays make a contact hole measurable as `|ExpectedNormalImpulse − NormalLoad · dt|`: the scheduler derives the applied normal impulse from the per-limb `NormalLoad` in 1/65536 kg m/s quanta, because the contract has no applied-normal-impulse channel. They are not a force request.

The schedule must cover every planned stance tick, and the contract rejects a plan whose stance tick has a non-positive expected impulse or a load share outside `(0, 1]`. The horizon is at most `H_plan = 64` ticks; the default is shorter, so a plan covers a few tens of ticks.

## 4. Two-slot lifecycle

`PlanDraft` and `CommittedPlan` share one fixed layout. `PlanDraft` exists only in the PCMF report on a `ReplanTick`; it is not executable. `CommittedPlan` is written atomically by the coupling layer at the tick boundary and is the only plan the kernel and predictor may apply. `PlanState` is `Draft`, `Committed`, `NoPlan`, or `Rejected`; only `Committed` is executable.

| Slot | Producer | Consumer | Authority |
|---|---|---|---|
| `PlanDraft` | PCMF, on query `N` of a `ReplanTick` | Coupling validation | None; cannot affect tick `N` |
| `CommittedPlan` | Coupling, at the end of a `ReplanTick` | Kernel and predictor, `N+1` and later | Executable in `[PlanValidFrom, PlanValidTo)` |

```text
tick N, ReplanTick
  apply the committed plan for N: committed at the last replan, or carried by a lease
  kernel step N
  PCMF drafts N+1 (PlanDraft) with PlanValidFrom = N+1
  coupling validates the draft against report N and commits it at the boundary
tick N+1
  apply the committed plan for N+1
```

`PlanId` is assigned at draft creation and retained through commit. `AppliedPlanId` names the plan in force; `ProposedPlanId` names the draft for `N+1`, equals `AppliedPlanId` on a refresh, and is `0` on a lease tick.

A `ReplanTick` occurs when no committed plan is valid for the tick or at the configured replan interval; every other tick is a `LeaseTick`. The tiered 4/8/16 near/mid/far cadence is not in the tree. On a lease tick the coupling performs no draft and no commit: it carries the committed plan, or extends `PlanValidTo` and `PlanLeaseTicks` together by one tick under `LeaseExtended`, up to `MaxLeaseTicks` (at most `H_plan = 64`). A lease never changes `PlanId`, `PlanValidFrom`, the support schedule, or anchors. It is what keeps the plan applied through pose ticks skipped by LOD.

### Refresh versus change

| Decision | Test | Result |
|---|---|---|
| Refresh | The pattern id is unchanged, the support mask agrees on every overlapping valid tick, and each overlapping plant keeps its support plane, foothold, and frame range | Keep `PlanId` and `PhaseEpoch`; extend validity; release no anchors; set `PlanRefresh` |
| Change | The pattern id differs, or a plant/release tick, support mask, chosen foothold, support plane, or frame range differs on the overlapping applied span | New `PlanId`; increment `PhaseEpoch`; release anchors only for the limbs whose support or foothold changed; report `Reason = PlanChanged` |
| Expiry | The applied plan reaches `PlanValidTo` with no replan | Not a refresh; release the held anchors, fall back, and report |

A refresh is not a new plan. Only a committed change increments the epoch and releases anchors, and it releases only the changed limbs. A lease preserves the schedule and confirms nothing.

## 5. The release tick and the drive window

At the enable tick the kernel arms `remaining` from the row's net impulse, `G(1) * impulse`. The kernel transition brake is not a plan input: it acts before the drive on a grounded no-input tick or a movement state change. The drive tracker spreads `remaining` over the remaining window; the window end is `LimbPlan[L].ReleaseTick` for that limb in the applied committed plan:

```text
T_rem  = max(ReleaseTick - N, 1) ticks
share  = integer quotient/remainder per Drive model section 5
```

A draft cannot supply this tick, and a plan committed for `N+1` cannot change the window used at `N`. A refresh or lease leaves the release tick of a plant already in force unchanged. A committed change that lands a different `ReleaseTick` re-bases `T_rem` on its first applied tick: a shorter window delivers the remainder faster and flushes it at the friction cap, and a longer window spreads it further. The total does not change; the conformance gate is G4 in [Drive numbers](DriveNumbers.md).

When no committed plan is valid for the tick, the window end comes from the contact window of the selected pattern, as the [Locomotion profile](../Reference/LocomotionProfile.md) states; if the pattern has no usable window, it falls back to the binding's stance window. The kernel's confirmed contact loss remains authoritative: if the plant ends before the window end, the remainder is voided and reported as `ImpulseShort`. A plan cannot extend a plant that has already lost contact.

## 6. Interaction with the plant counters

The drive counter belongs to the plant, not the plan. The plan changes the window; it never writes, resets, splits, or quantizes the counter.

| Event | Effect on `remaining` |
|---|---|
| New plant confirmed | `remaining` starts at zero and is armed at the enable tick from the blended net impulse; it is the plant's only drive counter |
| Refresh | Unchanged; the current plant's release tick is unchanged |
| Change, shorter window | Unchanged; the next share is larger; the total is unchanged |
| Change, longer window | Unchanged; the next share is smaller; the total is unchanged |
| Lease | Unchanged; window unchanged |
| No valid plan | Unchanged; window falls back to the pattern window, then to the binding stance window |
| Contact loss | Plant closes; the shortfall is reported; a later plan cannot reopen it |

The drive counter is integer impulse quanta, `1/65536 kg m/s`. A plan event changes neither the counter nor the spread, so the G4 window check can compare within one quantum.

## 7. Failure and fallback

| Case | Behavior |
|---|---|
| Plan draft rejected (window, lease, capacity, frame references, expected load) | Never committed; the applied plan stays in force if still valid |
| No support plane for a limb | `NoCandidate`; no support invention; fall back to the last valid plan, otherwise to confirmed contact only |
| No valid foothold, but a support plane exists | Carry a real point with `Saturated` and `LowConfidence`; the plan remains valid |
| Lease expires with no replan | `LeaseExpired`; release anchors with `PlanExpired`; use confirmed contact and the pattern window |
| Teleport, rollback, or mode switch | Invalidate the applied plan, release anchors, use the last actual report; the next replan assigns a new id |
| LOD-skipped pose tick | No draft or commit; the lease carries the applied plan |
| Contact transition not in the plan | `UnpredictedTransition`; no predicted force; record a contact hole |
| Plan disagrees with a loaded contact | Kernel contact wins; report the mismatch; no invented support |
| Capacity overflow | Reject the whole plan; never truncate the support schedule |

A failure falls back without a teleport, an invented contact, or a second body writer. The predictor falls back to the last actual report when the plan, phase window, anchor, or confidence does not pass its gate.

## 8. Acceptance

- Tick `N` executes only a `CommittedPlan` with `PlanValidFrom <= N < PlanValidTo`; a draft never affects `N`.
- A refresh keeps `PlanId` and `PhaseEpoch` and releases no anchor; a change increments both and releases only the changed limbs; expiry releases the held anchors.
- Every planned stance tick has a positive expected normal impulse, and its load shares sum to one.
- A lease extends `PlanValidTo` and `PlanLeaseTicks` together, never beyond `MaxLeaseTicks`, and carries LOD-skipped pose ticks.
- A change to `ReleaseTick` leaves the delivered impulse within one quantum, and the plant counters stay integer and conserve the authored total.
- The same query, inputs, and decision record produce the same plan.
- A plan failure falls back without a teleport, invented support, or fabricated contact.

## Related documents

- [Drive model](DriveModel.md): the signed impulse and the cone that consume the window, and the transition brake that precedes them.
- [Phase model](PhaseModel.md): the contact window and pattern that the schedule samples.
- [Frame pipeline](FramePipeline.md): where draft, commit, and lease occur in the tick.
- [Motion contract](Contract.md): plan fields, capacities, and validation.
- [Foot slip metric](SlipMetric.md): the anchor that a change or expiry releases.
- [Locomotion profile](../Reference/LocomotionProfile.md): the per-animation, per-part values that arm the counters.
- [Status](Status.md): the canonical status matrix.
