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

## Output

`ContactPlan` for horizon `H` (for example 20-40 ticks):

| Field | Meaning |
|---|---|
| `PlanId` | Monotonic id/epoch; invalidates older plans |
| `PatternId` | Discrete contact pattern used |
| `LimbPlan[L]` | Per limb: plant/release ticks, candidate foothold, chosen foothold, support plane id, confidence, swing clearance |
| `SupportSchedule` | Per tick: support mask, double-support/flight state |
| `FootholdCandidates[L][K]` | Candidate points, normals, score, validity |
| `PlanFlags` | Saturated, no-candidate, low-confidence, fallback |

The plan is a **proposal**. The kernel confirms contact from geometry/load; the plan cannot invent support. A plan failure falls back to the last valid plan or to the current kernel contact, with reduced confidence.

## Planner

1. Extend the reachable trajectory and the selected contact pattern over the horizon.
2. Generate candidate footholds around the nominal landing point: project the swing target onto the height field/support plane, search a small window, reject slopes/edges beyond the profile, score by reach, support area, step height, and continuity.
3. Select a foothold per limb with hysteresis (prefer the previous/current candidate; change only on a validity/support change).
4. Build the support schedule from the contact windows and the selected footholds; mark double support/flight/landing.
5. Validate: every stance limb has a support point; no foot target outside reach; no penetration; step height within profile; no teleport.
6. Emit the plan with confidence and flags.

The planner is deterministic: fixed candidate ordering, fixed score tie-break (lower index), no wall clock, and a fixed horizon.

## Coupling with the kernel and predictor

- The kernel query carries the height-field window and support planes; the PCMF planner consumes them.
- The PCMF proposal carries the plan id, per-limb windows/footholds, and confidence to the predictor.
- The predictor uses a support channel only when the plan is valid for that tick, the phase window contains the tick, and the anchor/confidence gate passes. Otherwise it falls back; the contact transition is not predicted.
- The kernel's actual contact/force remains authoritative. A plan that disagrees with a loaded contact is rejected for that limb and reported.
- A plan change increments `PlanId`; anchors are released/reconciled by a bounded pose correction, not a snap.

## Terrain and morphology

Flat/slope: project onto the support plane with a small candidate window. Stairs: candidates on the tread, reject the riser, set swing clearance and foot pitch. Rough: height-field candidates with support-area score; reject unsupported/penetrating points. Moving platform: add surface velocity to the chosen foothold. Non-humanoid: per-limb reach/foot frame from the morphology profile; no species branch.

## Failure and degradation

| Case | Behavior |
|---|---|
| No candidate | Keep the last valid foothold/plan; mark low confidence; swing may shorten; no invented support |
| Plan invalid (reach/penetration/step) | Reject limb plan; fall back to current contact; report |
| Contact transition unpredicted | One-tick force hole is allowed and reported; no predicted impulse |
| Height field missing | Use support planes; lower confidence; no step-height invention |
| Teleport/rollback/mode switch | Invalidate plan; new plan id; clear anchors |
| Budget exceeded | Reduce horizon/candidate count; keep the current plan; no wall-clock decision |

## Contract fields

`ContactPlanV2` carries `PlanId`, `PatternId`, `PhaseEpoch`, per-limb windows/footholds/confidence, support schedule, flags, and candidate count. It is fixed-capacity; overflow rejects the plan, not silently truncates support. The plan is validated for finite values, reach, normal, support area, and step height before use.

## Acceptance

- Every stance tick in a validated plan has a support point; no stance without a plan/confirmation.
- Stair/rough tests show chosen footholds (not only a projected plane) and bounded slip/penetration.
- A plan failure falls back without a teleport or a fabricated contact.
- Predictor uses a plan only with valid phase/anchor/confidence; contact transitions are reported.
- Same query/plan inputs/decision record produce the same plan.

## Related documents

- [Phase model](PhaseModel.md): windows/pattern.
- [Latency](Latency.md): prediction validity at transitions.
- [Motion adaptation](MotionAdaptation.md): field/solve and terrain.
- [Contract v2](ContractV2.md): plan fields/capacity.
- [Architecture review](ArchitectureReview.md): finding F5.
