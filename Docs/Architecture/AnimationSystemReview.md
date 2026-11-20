# PCMF acceptance gates

This page lists the acceptance gates for the physics-coupled motion field (PCMF). The PCMF is specified in [Motion adaptation](MotionAdaptation.md); these gates determine when a prototype is ready for review. No PCMF measurement is claimed here. The kernel is implemented and verified; the PCMF is a target design.

## Requirements

| Requirement | Design response | Gate |
|---|---|---|
| Good results from little data | Compact field of at most 20 cycles, 300 key poses, 2 MB; coverage grid | Quality-vs-clips and leave-one-clip-out against the declared quality delta; 95% valid-cell fraction is a planning reference |
| Future performance reference | Shared field, one FK, one contact pass, no per-tick allocation, LOD and staggered jobs | Planning reference only: field/solve animation CPU p95 about 1.5 ms, p99 about 2.0 ms, plus a 1-2 us planner line, on a named host at a declared LOD; not a gate |
| Physics-authoritative continuity | Committed plan, kernel-predicted force-limited query, kernel contact/force authoritative, phase proposal | Input-off and backend-swap leave kernel state unchanged; a phase proposal cannot veto a valid contact; tick N uses the plan committed at N-1 |
| Kernel force/impulse feedback | Per-limb normal/tangential force, impulse, load, traction, and slip in contract v2 | A force step changes pose/phase and does not move the body except through kernel force; no oscillation |
| Multi-contact physical load | Mandatory equilibrium QP at 3+ contacts or heterogeneous normals; static/kinetic cone; fail closed | Force/torque residual within tolerance; no silent load-share fallback; non-convergence flagged and unpropelled |
| Braking and energy | Signed positive budget, separate brake authority, regenerative sink/cap | Quick-stop and downhill stop; brake-only tick does not raise body energy; ledger closes |
| Contract transport | 20.12 position/root, 8 limbs x 4 sole contact frames, plan slots, `SkeletonId`/`FieldEpoch` | Round-trip at worst-case capacity without overflow; malformed/overflow rejected |
| Physical terrain response | Support frame, step height, surface normal, contact plan; foot roll, lean, pelvis, reach | Terrain matrix with bounded slip, penetration, floating, reach, and lean; no teleport or limb stretch |
| Determinism | Kernel fixed-point bitwise; PCMF decision-record replay | Same inputs and recorded decisions produce the same pose, report, and display residual; LOD/plan/phase/field/mode recorded |
| Independent validation | Golden scenes, A/B, blind visual comparison, independent validator | Validator did not write the PCMF; results reproducible from the recorded inputs; `--rm` and borrowed grounding disabled |

## Data gate

- At most 20 canonical cycles, 300 key poses, and 2 MB per field.
- Coverage grid over speed, yaw rate, lateral velocity, aim, support normal, step height, phase, load, and style, weighted by expected use; cell validity uses the reconstruction-error metric in [Field asset](FieldAsset.md). A 95% valid-cell fraction is a planning reference, not a claim.
- Quality-vs-clips and leave-one-clip-out use the `delta_e <= 0.05` design target; this is not a measured result.
- Discrete contact patterns; no fractional support; fallback cell for uncovered queries.
- A cycle covers a direction only if authored for it or covered by a validated mirror/rotation/retarget map; no 8-way claim is inferred from a cycle count.
- `SkeletonId` and `FieldEpoch` match the field and character; a mismatch rejects the field/plan.
- Contract transport round-trips 8 limbs x 4 sole contact frames and the plan schedule without overflow or support-plane aliasing.

## Performance planning reference

- Planning reference: 100 characters, field/solve animation CPU p95 about 1.5 ms and p99 about 2.0 ms on a named host, plus the amortized planner line; not a hard gate.
- One FK per character per tick; one contact pass; zero steady-state allocations.
- One shared field at most 2 MB; per-character state at most 64 KB after compaction.
- The 1.5 ms is field/solve animation CPU only. The end-to-end planning reference includes the planner, kernel, coupling, probes, and pose apply; see [Performance budget](../Reference/PerformanceBudget.md). No measured PCMF performance is claimed.

## Authority gate

- Input-off and backend-swap leave the kernel state unchanged for the same contact input.
- The PCMF cannot write canonical position, velocity, facing, or height.
- Kernel contact/force is authoritative; an animation phase/plan proposal cannot veto a valid contact.
- Tick N executes only a committed plan with `PlanValidFrom <= N < PlanValidTo`; a draft never affects N.
- A refresh keeps `PlanId`/`PhaseEpoch` and releases no anchors; a committed change releases only anchors for limbs whose support/foothold changed.
- A plan lease keeps the applied plan across declared LOD-skipped pose ticks.
- A predicted support channel requires a valid applied plan, phase window, anchor or planned foothold, contact state, and confidence. Predicted impulse is capped and prediction debt is recorded.
- `DisplayRootResidual` stays within per-tick and per-plant caps; visible-root motion cannot write canonical state. The `--rm` path and borrowed display grounding are excluded from authority and acceptance.

## Plan and contact gate

- Plan/contact decisions at tick N use only the committed plan from the last `ReplanTick` or a carried/extended lease; `Replan` versus `Lease`, refresh, and change are distinguishable in the decision record.
- Contact prediction states are `Confirmed`, `PlanConfirmedSpeculative`, or `UnpredictedTransition`; a plan-confirmed speculative contact uses a bounded normal pre-contact ramp with no tangential propulsion.
- Every unpredicted transition has a hole record; hole rate, maximum hole impulse, and maximum hole duration are reported per scenario against thresholds declared before the run.
- The zero-age contact-input claim is limited to steady support; speculative, leased, and fallback channels are labeled.
- A failed speculative ramp is recorded; it becomes a hole only if it persists beyond the pre-contact window.

## Contact-model gate

- Three or more contacts, normal spread above `NormalDeviationTol`, or an analytic force/torque residual above `EquilibriumResidualTol` use the equilibrium QP.
- Sticking contacts satisfy the static cone; sliding contacts satisfy the kinetic cone with `mu_k <= mu_s`; stick/slip transitions have hysteresis.
- Force and torque residuals are within the declared tolerance; a non-converged or infeasible QP fails closed, reports `EquilibriumNotConverged`, and never silently uses the analytic share.
- The QP moment equation is a static wrench balance; yaw remains an accounted non-contact channel, and no contact-torque claim is made.

## Force and energy gate

- A per-limb force step changes pose/phase within a bounded latency.
- The body does not move except through the kernel's own force; the correction does not add net positive work.
- No oscillation or self-excitation; filtered, deadbanded response.
- A force response is a pure function of the recorded query/decision set.
- High-speed quick-stop and downhill braking reach the requested speed without a zero-impulse fallback.
- A brake-only tick does not increase body energy; `RegenStored` stays within `E_regen_cap`; `Dissipated` absorbs the remainder; the ledger closes within one quantum.

## Terrain gate

- Flat, 12/22/32-degree slopes, 0.18 m stairs, platform, ridge/beam, rough ground, and moving platform.
- Bounded absolute anchor slip in the contact frame or 3D, normalized by foot length or stride.
- Bounded penetration, floating, reach error, body/pelvis lean, foot roll, and display-root residual.
- One display-root stage; per-tick and per-plant caps and cumulative ledger hold across plants; the residual is in replay.
- Multi-point foot frame for stairs, ridges, and roll; lowest-support root height with reach clamp.

## Continuity and determinism

- Contact survives transitions and turns; no foot snap or phase flicker.
- Contact holes are classified and measured by rate, impulse, and duration; a plan-confirmed pre-contact ramp is not an absolute-hole failure.
- The zero-age contact-input claim is limited to steady support.
- Replay includes predicted report, applied/proposed plan ids and validity, plan draft/commit, phase/field/skeleton epoch, LOD/mode, anchors, contact holes, prediction debt, energy ledger, and display-root residual.
- Kernel fixed-point is bitwise; the closed PCMF loop is replay-deterministic by decision record, not cross-platform bitwise.

## Status

The PCMF is specified for a bounded implementation prototype. The kernel is implemented and verified for its current paths; the mandatory equilibrium trigger, fail-closed behavior, and signed braking ledger are specified targets and are not reported as measured. The reference Motion Matching/foot-lock/grounding backend is a comparison baseline and is not evidence for the PCMF. See [Status](Status.md) for the single status matrix.

## Related documents

- [Motion adaptation](MotionAdaptation.md): PCMF representation and computation.
- [Claim boundary](ClaimBoundary.md): physical vs accounted channels.
- [Phase model](PhaseModel.md), [contact plan](ContactPlan.md), [contract v2](ContractV2.md), [field asset](FieldAsset.md).
- [Status](Status.md): status matrix.
- [Performance budget](../Reference/PerformanceBudget.md).
