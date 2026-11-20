# Architecture review

Status: document-only review of the CBL architecture. Scope: `Docs/**` and both paper sources. The review excludes code inspection, measurements, and experimental results. It asks whether the specified design is self-consistent, whether its boundaries are closed, and whether its invariants can hold.

**Resolution.** The findings are closed as design decisions in the docs/paper; see [Resolution](#resolution).

**Verdict.** The boundary discipline is sound. One writer per quantity, a quantized canonical state, and a typed coupling contract are the right skeleton. The design is not yet closed in four places: the physical claim boundary (height, facing, collision), the predicted-contact loop, the phase and contact-plan model, and the contract/data plane. These are design gaps, not measurement gaps.

## Findings

| ID | Finding | Severity | Document status |
|---|---|---|---|
| F1 | "Fully physical" covers horizontal displacement only; height, facing, and collision are kinematic | P0 | Partly acknowledged; the paper still generalizes |
| F2 | Stance is a prescribed foot velocity; the kernel is a velocity servo | P1 | Not stated |
| F3 | The predictor can create a phantom contact for one tick; correction arrives after the impulse | P0 | L3 asserts it, but no mechanism enforces it |
| F4 | Phase is used by every layer but is never defined | P0 | Not defined |
| F5 | No contact or foothold plan; the reachable trajectory needs a future contact schedule | P0 | Acknowledged in research notes |
| F6 | The contact-constrained solve leaves `F(dq)`, one-FK, and convergence semantics open | P0 | Equations only |
| F7 | `MotionQueryV2` / `MotionReportV2` are not yet a stable, validated boundary | P0 | Partly stated |
| F8 | The contact-capacity model does not cover the 100-character target | P1 | Not stated |
| F9 | Kernel determinism does not extend to the closed animation loop | P1 | Partly stated |
| F10 | The compact field's coverage and contact-pattern validity are unproven by construction | P1 | Partly stated |
| F11 | The foot contact model is one plane per limb; stairs, ridges, and roll are not representable | P1 | Acknowledged in research notes |
| F12 | The authoring schema does not carry the contact program or the field asset | P1 | Acknowledged as future work |
| F13 | Morphology neutrality holds at the contract, not at the field or the gates | P2 | Partly stated |
| F14 | Authority modes, external interaction, and network correction are not closed | P2 | Partly stated |
| F15 | Multiple normative tick orders and status tables contradict each other | P0 | Contradictory |
| F16 | There is no end-to-end frame budget for 100 characters | P1 | Not stated |

## F1. The physical claim boundary

**Evidence.** The paper defines "fully physical" over position, velocity, facing, and vertical height, and then says the forces that move the body are contact impulses ([cbl-kernel-en.tex](../Paper/cbl-kernel-en.tex)). Height is a contact/step plan ([Kernel.md](Kernel.md)), but the reference path is a host sweep followed by a downward probe that places the body proxy on the support, absorbs the normal velocity, and books lift work ([DemoArchitecture.md](../Implementation/DemoArchitecture.md)). The research notes state that uphill potential energy still comes from the kinematic snap, not the drive ([grounding-and-slopes.md](../Research/grounding-and-slopes.md)). Facing is also kinematic: the demo rotates horizontal velocity with body yaw, and the paper limits contact torque to a static wrench balance ([cbl-kernel-en.tex](../Paper/cbl-kernel-en.tex)). Collision is kinematic collide-and-slide.

**Risk.** Vertical meters and yaw changes are not produced by the impulse solve. Potential energy can enter outside `P dt`; velocity direction can change without an angular impulse. "Every meter of displacement comes from the contact-impulse solve" is true only on the horizontal plane. The energy tests cover kinetic energy, not potential energy or angular momentum.

**Required change.** Split the claim into a physical horizontal channel and accounted kinematic channels. Add a table of accounted channels: writer, actuator, budget, energy and momentum accounting, and failure mode. Alternatively, implement height and facing as contact constraints with impulses and an extended energy budget.

## F2. The stance model is a velocity boundary

**Evidence.** For one support foot, `v_body = -v_foot_model` and `J = m (v_body - v_current)` ([Kernel.md](Kernel.md)). Dual support blends reverse foot velocities with weights 0.5 and 0.75. The host writes the reverse of the foot-to-body velocity into the contact snapshot as surface velocity ([FramePipeline.md](FramePipeline.md)). Without it, rigid-body friction removes walking speed every step ([HostIntegration.md](../Reference/HostIntegration.md)). The demo requests speed as open-loop `wish x GaitSpeed` ([DemoArchitecture.md](../Implementation/DemoArchitecture.md)).

**Risk.** The body still tracks an animation-derived foot speed. The kernel turns that target into an impulse, but the source of the displacement target remains the clip, the stride calibration, or the playback rate. "Contact is the only propulsion" is formally true and causally weak. A null backend or a zero surface velocity would expose how much of the motion is animation-authored.

**Required change.** Document the stance as a prescribed-velocity contact boundary, not a free rigid body. Add a "velocity source" section that separates contact program, terrain, balance, and playback. State the claim as "animation cannot write canonical state; it influences it through the stance boundary and accounted contact impulses."

## F3. Predicted contact and the post-impulse correction

**Evidence.** A support foot that is about to lift stays support for the predicted tick unless the animation has already released it ([Latency.md](Latency.md)). The correction is applied to the next step's contact input, not to the body ([cbl-kernel-en.tex](../Paper/cbl-kernel-en.tex)). L3 asserts that prediction cannot add energy, but the specified enforcement path is the correction, not the predicted impulse ([Latency.md](Latency.md)).

**Risk.** The kernel can apply propulsion or friction from a foot that is already lifting. The body receives the impulse before the actual report arrives. In the opposite direction, a landing foot is not predicted, so a force hole can appear at the same transition. Both cases occur at every footfall or liftoff, exactly where contact correctness matters most. The predicted report becomes a second contact authority.

**Required change.** Require an anchor, a phase window, and a contact confidence before a support channel is predicted. Cap predicted normal and tangential impulse by the validity mask. Add a prediction-debt ledger that records the impulse and energy difference and repays it with a bounded, observable correction. Make contact transition a first-class state: double support, flight, landing. If contact changes remain unpredicted, state one-tick staleness at transitions as a claim boundary.

## F4. Phase has no definition

**Evidence.** The control vector contains phase and phase rate; primitives carry `c_i(phi)`; the report carries a phase proposal; the predictor uses phase age; the pattern data has a phase mask. No document defines the phase domain, the per-limb versus body phase, the contact window, the plant/release event, or the phase estimator. The blended contact schedule `c^0 = sum w_i c_i` produces fractional contact.

**Risk.** Contact timing, anchor lifetime, prediction validity, and force feedback all depend on an undefined quantity. The solve needs a binary support set, not a fractional contact. Phase warping can move the foot away from the kernel contact, and the phase proposal cannot veto that contact, so the two authorities can persist in disagreement.

**Required change.** Add a phase model document: per-limb phase, body reference phase, phase rate, offsets, contact windows, duty factor, double support and flight, event producers and consumers, estimator, warp bounds, and a conflict-resolution table. Put the phase units and epoch in the contract.

## F5. No contact or foothold plan

**Evidence.** The PCMF "proposes a contact plan", but the contract carries only a phase proposal and anchors. The kernel receives contact geometry from host probes, not from the PCMF plan. The reachable trajectory must be integrated under the actual contact schedule, but that schedule is a PCMF output. The query environment block lists footprints, heights, and confidence without a schema ([MotionAdaptation.md](MotionAdaptation.md)). The research notes list "no footstep planning" as a known limit ([grounding-and-slopes.md](../Research/grounding-and-slopes.md)).

**Risk.** On stairs and rough ground, the foot must be placed on a chosen foothold, not projected onto the plane under the current pose. The trajectory and the contact schedule are mutually dependent. Without a plan, the terrain gate cannot be met by the stated solve.

**Required change.** Add a contact planner with a horizon, candidate footholds, a support schedule, and a failure fallback. Extend the query with candidate footholds and a height-field window. Define how the kernel accepts a contact plan and how a plan failure degrades.

## F6. The contact-constrained solve is under-specified

**Evidence.** The objective contains `P(dq)`, `F(dq)`, anchors, support planes, root height, aim, and force response. The text says one FK after all constraints. The solver is projected Gauss-Newton with an active set. `F(dq)` is described only qualitatively in the force table. Root height is `max_l(n_l^T p_l) + h_pelvis`. There is no constraint priority, no infeasibility fallback, and no active-set tie-break.

**Risk.** Evaluating `P(dq)` and `F(dq)` normally needs FK or a linearization; the one-FK claim and the 4 us solve budget are not reconciled. Conflicting anchors, reach, root height, and aim can make the problem infeasible. The force-feedback contribution has no mathematical definition.

**Required change.** Specify the solve parameterization, the analytic FK or Jacobian, the exact meaning of one FK, the force-to-pose map, the hard and soft constraint split, the priority order, the warm start, the deterministic tie-break, and the failure flag. Replace `h = max(...)` with an explicit support-height policy.

## F7. The V2 contract is not yet a stable boundary

**Evidence.** The contract types are said to live in the kernel because they are part of the stable C ABI ([Overview.md](Overview.md)). The C ABI lists step, contact, arbitrate, snapshot, and hash functions only ([CAbi.md](../Reference/CAbi.md)). The backend operation is a C++ reference call with a `PoseBuffer`. The report allows final transforms or a pose handle. Capacities are fixed but not documented.

**Risk.** Backend replacement is proven only inside one C++ ABI. A pose handle has an undefined lifetime across a library boundary. A buggy or hostile backend can affect the kernel through the predicted report, and the contract validates layout, not plausibility.

**Required change.** Publish a contract field table: name, type, unit, frame, capacity, version, and invalid value. Choose inline fixed-capacity transforms or a clearly owned pose buffer. Add finite, range, anchor, phase, and force validation. Either extend the C ABI to query and report or narrow the "stable C ABI" claim to the kernel step.

## F8. Capacity does not match the crowd target

**Evidence.** The default snapshot is `CollisionSnapshotT<64, 512>`, 37,928 bytes ([CAbi.md](../Reference/CAbi.md)). The target is 100 high-precision characters ([cbl-kernel-en.tex](../Paper/cbl-kernel-en.tex)). A humanoid with toe, heel, and sole probes already exceeds a handful of contacts per character.

**Risk.** One world snapshot cannot hold 100 characters. If each character owns a snapshot, the memory and query budget change. Capacity truncation silently drops contact, which for the kernel means lost support or propulsion.

**Required change.** State whether the snapshot is per character or per world. Budget actors and contacts for 100 characters. Define contact priority and eviction. Add contact LOD that preserves at least one support contact per character.

## F9. Closed-loop determinism

**Evidence.** The fixed-point path is bitwise reproducible; the floating path is reproducible on the same binary and platform ([NumericModel.md](../Reference/NumericModel.md)). The PCMF uses softmax, top-k, floating exp, projected iterations, LOD, and job stagger. L7 requires the same inputs and actual report to produce the same state hash. The ECS contract has no `WorkingState` component, although the step uses a working residual ([EcsContract.md](../Reference/EcsContract.md)). LOD can be selected when the budget is exceeded.

**Risk.** One floating PCMF in the loop breaks the kernel's bitwise guarantee. The canonical state is not a sufficient statistic: residual, contact hysteresis, anchors, filters, ledger, and prediction history are hidden. A wall-clock LOD decision is a non-deterministic input.

**Required change.** State the determinism scope: kernel-only or full system. For a full system, quantize or canonicalize field weights, pose, and phase, and fix the top-k and reduction order. Record LOD, mode, and prediction decisions in replay. Extend the ECS and rollback contracts to every hidden state.

## F10. Field representation and coverage

**Evidence.** The control vector has body speed, yaw rate, lateral velocity, phase rate, phase, support normal, step height, path samples, aim, per-limb load, per-limb force, and style. The field has at most 20 primitives, 300 key poses, and 2 MB. Weights are softmax with a top-k cutoff. Contact schedules are binary per primitive but are blended into a fractional schedule. The 95% coverage gate has no metric.

**Risk.** Twenty primitives in a high-dimensional control space can collapse to nearest-neighbor behavior or over-blend. Fractional contact is not a valid contact pattern. Direction, backpedal, strafe, and cross-step change the contact pattern, not only the pose. Coverage and continuity are asserted, not guaranteed.

**Required change.** Separate the contact pattern from the pose blend. Define a contact-schedule manifold or a discrete pattern selection with hysteresis. Specify partition-of-unity, top-k boundary handling, phase-warp monotonicity, and a coverage metric over the query distribution. Add a fallback when the field is outside coverage.

## F11. Foot contact, terrain, and the slip gate

**Evidence.** Each limb has one support plane. The solve constrains `n_l^T (y_l - p_l)`. Root height follows the maximum support point. The research notes state that collinear sole probes cannot express roll, that steep-slope strafe still penetrates, and that edge pitch is absent ([grounding-and-slopes.md](../Research/grounding-and-slopes.md)). The slip metric uses horizontal distance ([SlipMetric.md](SlipMetric.md)). The default gates are fixed: 45 mm slip, 0.3 m step, cos 45 degrees slope, 6 mm skin.

**Risk.** A single plane cannot represent a stair nosing, a ridge, or a rolled foot. The maximum-height root can overextend the lower leg. A horizontal slip distance under-reports motion along a slope, and a fixed millimeter gate does not scale with foot size or morphology.

**Required change.** Introduce a foot contact frame with multiple points or a plane gradient, plus roll and pitch. Define the root-height policy: lowest support, highest support, or center of mass. Measure slip in the contact plane or in 3D, normalized by foot length or stride. Move the fixed constants into a per-morphology profile.

## F12. Authoring schema

**Evidence.** The LDF reference documents the top-level document and capacities, not the fields of `LocomotionPattern`, `TurnConstraint`, `ImpulseProfile`, or `MediumResponse` ([LdfSchema.md](../Reference/LdfSchema.md)). Per-limb force sites live in host tuning. The field asset has build steps but no binary format or version. A unified editor and hot reload are future work.

**Risk.** The designer-facing claim is not closed: the data a designer can edit is not the data that drives the result. The field asset cannot be built, versioned, or reloaded safely. Per-limb force sites are lost at the contract boundary.

**Required change.** Add sub-schemas for pattern, turn, profile, medium, force site, gait, and style. Define the field asset header, version, basis, coefficients, anchors, metric, temperature, coverage metadata, and checksum. Move per-limb force sites out of host tuning. Define hot-reload invalidation for anchors and phase.

## F13. Morphology and scale

**Evidence.** The contract carries up to eight limb channels. The field pose is `B C_i(phi) + mean pose`, with a shared basis and skeleton-specific `J`. The six-leg test covers the kernel path only. The gates use fixed meters and fixed angles.

**Risk.** Contract neutrality is not field generality. A shared field cannot span different joint counts, limb counts, or proportions without a retarget map and a topology definition. Fixed gates do not scale from a humanoid to a large creature.

**Required change.** Separate "the contract is morphology-neutral" from "the field is morphology-neutral." Define the retarget map, limb-role mask, and field prior per topology. Scale step, slip, skin, and slope gates by body dimensions.

## F14. Modes, external interaction, and network

**Evidence.** `Coupled` is "removed from the target contract, or implemented as a bounded request with a consumer" ([Coupling.md](Coupling.md)). Mode hysteresis has no thresholds. Network correction switches to kernel mode and releases anchors, with no server authority or reconciliation model. There is no sanctioned channel for gameplay impulses, montage, clamber, ragdoll, or vehicles.

**Risk.** The authority matrix is not closed, so a host cannot implement the modes unambiguously. A push, explosion, or montage must either bypass the kernel, violating one writer, or remain unsupported.

**Required change.** Close the mode matrix with transition and blend rules. Add an external impulse grant and an authority handoff for montage, ragdoll, and vehicles. Define network authority, prediction reconciliation, and rollback scope, or remove the network claim.

## F15. Normative documents contradict each other

**Evidence.** The overview predicts the next report after the PCMF; the frame pipeline places coupling at stage 9; the latency target predicts before the kernel step; the paper also predicts before the step. The paper still says animation search runs at 30 Hz. `Animation/` is both the target PCMF location and the borrowed baseline. The status tables describe height and facing with different scopes (implemented model versus target contract), which reads as inconsistent.

**Risk.** Implementers and tests can target different architectures. The most consequential case is the tick order: predict-before-step and predict-after-step produce different contact authority and different acceptance results.

**Required change.** Declare one normative tick sequence. Mark every other sequence as baseline or example. Replace the per-document status tables with one status matrix. Remove the 30 Hz search line. Separate the target PCMF module from the borrowed baseline.

## F16. End-to-end frame budget

**Evidence.** The 1.5 ms gate is animation CPU only and excludes the kernel, coupling, probes, and rendering ([PerformanceBudget.md](../Reference/PerformanceBudget.md)). The kernel budget is 0.07 to 0.15 ms per character for common humanoid motion. One hundred characters therefore consume 7 to 15 ms before animation. Contact probes and collision sweeps are not aggregated. The kernel stays at 60 Hz for all characters.

**Risk.** The 100-character claim can fit the frame only if the kernel is at the measured low end or if the budget range is not a crowd budget. There is no kernel LOD or spatial partition model for a crowd.

**Required change.** Add an end-to-end budget: kernel, probes, coupling, animation, and pose apply. Define quality tiers and a kernel LOD or spatial partition. Report the crowd budget against the frame, not only against animation CPU.

## Priority

**P0, before a PCMF prototype.** F1, F3, F4, F5, F6, F7, F15. F15 is cheap and prevents implementation divergence. F1 and F3 change the claim and the loop; F4 and F5 are the missing core models; F6 and F7 decide whether the solve and the backend can be built.

**P1, before a production claim.** F2, F8, F9, F10, F11, F12, F16. These decide whether the field, the crowd, the terrain, and the replay story hold.

**P2, before integration with a game.** F13, F14. These expand the target beyond a humanoid locomotion slice.

## Resolution

The findings above are closed as **design decisions** in the docs/paper. This is a document resolution, not an implementation measurement.

| Finding | Resolution | Status |
|---|---|---|
| F1 | Claim split into physical horizontal/contact + accounted height/facing/collision; writers/budgets/failure table; paper abstract/positioning updated | Closed (design) |
| F2 | Stance documented as a prescribed-velocity contact boundary; velocity-source table; causal claim "animation cannot write canonical state" | Closed (design) |
| F3 | Support prediction requires plan/phase window/anchor/confidence; impulse cap + prediction-debt ledger; contact transitions first-class; unpredicted transitions are reported one-tick holes | Closed (design) |
| F4 | [Phase model](PhaseModel.md): body/limb phase, domain, windows, events, estimator, warp, conflict table, contract fields | Closed (design) |
| F5 | [Contact plan](ContactPlan.md): horizon, candidates/footholds, support schedule, kernel acceptance, failure fallback | Closed (design) |
| F6 | Solve parameterization, analytic FK/Jacobian + one full FK, `F(dq)` linearization, hard/soft priority, warm start/tie-break/failure, lowest-support root policy | Closed (design) |
| F7 | [Contract v2](ContractV2.md): field/capacity/units, caller-owned pose buffer, validation, C-ABI scope | Closed (design) |
| F8 | Per-character snapshot/contact capacity, 100-character budget, priority/eviction, support-preserving contact LOD | Closed (design) |
| F9 | Determinism scope: kernel fixed-point bitwise; PCMF decision-record replay; ECS WorkingState/PCMFState; Numeric model updated | Closed (design) |
| F10 | Discrete contact patterns + pose field; partition-of-unity/top-k/phase-warp rules; coverage metric/fallback in [Field asset](FieldAsset.md) | Closed (design) |
| F11 | Multi-point foot frame/plane gradient/roll-pitch; lowest-support root; contact-frame/3D slip normalized by foot/stride; per-morphology gates | Closed (design) |
| F12 | Field binary header/version/checksum, coverage metadata, hot reload; LDF sub-schemas including force site/gait/style | Closed (design) |
| F13 | Contract neutrality vs field neutrality separated; topology/retarget/limb-role map; scaled gates | Closed (design) |
| F14 | Mode matrix; external impulse grant/authority handoff; network model or removed claim; no hidden Coupled path | Closed (design); network implementation absent |
| F15 | One normative predict-before-step tick in Overview/FramePipeline/Latency/paper; Status matrix added; 30 Hz search line removed; target module separated from reference backend | Closed |
| F16 | End-to-end crowd budget (kernel 7-15 ms + coupling/PCMF/pose apply), quality tiers, kernel LOD/spatial partition, contact capacity | Closed (design) |

The remaining residuals are explicit: height/facing/collision are accounted, not contact-impulse physical; PCMF/phase/plan/contract/field are specified but not measured; network reconciliation is not implemented; the 1.5 ms is animation-only and no end-to-end crowd claim is made. These are boundaries, not hidden assumptions.

## Required documents

| Document | Content | Status |
|---|---|---|
| `PhaseModel.md` | Phase algebra, contact windows, events, estimator, warp rules, conflict resolution | Created |
| `ContactPlan.md` | Foothold planner, horizon, candidate footholds, support schedule, failure fallback | Created |
| `ClaimBoundary.md` | Physical versus kinematic channels, accounted work and impulse, determinism scope | Created |
| `ContractV2.md` | Field table, units, frames, capacities, pose transport, validation, versioning | Created |
| `FieldAsset.md` | Binary format, build pipeline, coverage metric, versioning, hot reload | Created |
| `ArchitectureReview.md` | This review as a tracked checklist | Tracked |

## What to keep

- One writer per quantity, with a typed boundary and a separate coupling contract.
- A quantized canonical state and a fixed tick as the replay and rollback base.
- The explicit claim boundary and the borrowed-component labeling.
- Absolute anchor slip as the primary contact metric, once its plane and scale are defined.
- The data, performance, authority, force, and terrain gate structure.
- The replaceable backend direction, once the pose lifetime and validation are closed.

## Related documents

- [Overview](Overview.md): layers and ownership.
- [Kernel](Kernel.md): body state, contact, and the height channel.
- [Motion adaptation](MotionAdaptation.md): field representation, solve, and data construction.
- [Coupling](Coupling.md): contract, schedule, modes, and degradation.
- [Latency](Latency.md): predictor-corrector and its invariants.
- [Animation system review](AnimationSystemReview.md): PCMF design review and gates.
- [Foot slip metric](SlipMetric.md): absolute anchor slip.
- [Performance budget](../Reference/PerformanceBudget.md): kernel and PCMF budgets.
