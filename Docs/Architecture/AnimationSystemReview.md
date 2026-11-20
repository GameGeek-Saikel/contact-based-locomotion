# Animation system review

Status: design review of the target architecture. The review covers the **physics-coupled motion field (PCMF)** specified in [Motion adaptation](MotionAdaptation.md), not the borrowed Motion Matching demo. The PCMF is approved for implementation as a bounded prototype, subject to the gates below. The borrowed demo is a comparison baseline, not the review target. The document-level findings and resolutions are tracked in [Architecture review](ArchitectureReview.md); the single status matrix is [Status](Status.md).

## Mandate

The owner requires five properties:

1. Good results from relatively little data; no large, high-quality animation database.
2. At most 1.5 ms of animation CPU for 100 high-precision characters, about 15 us per character per tick.
3. Continuous and coherent, with the physical movement state as authority and deep coupling to the kernel.
4. Kernel force/impulse data as animation feedback.
5. Physical terrain response: slope contact, body lean, no floating, teleporting, or limb distortion.

The reference directions are The Last of Us Part II's MotionModel/future trajectory, Red Dead Redemption 2's continuous feature-space Motion Matching, and Horizon Forbidden West's torso-facing strafe.

## Review panel

| Role | Scope | Main question |
|---|---|---|
| Data and representation | Field size, coverage, control vector, basis, style, retarget | Can a compact field meet the quality bar? |
| Performance | Per-stage cost, 100-character budget, LOD, sharing, memory | Can 100 characters stay within 1.5 ms? |
| Physics authority and coupling | Query source, force feedback, phase authority, continuity, latency | Is the physical state authoritative, and does force drive pose? |
| Terrain and validation | Contact, slope, stairs, rough, moving platform, IK, acceptance | Does the system respond physically without artifacts? |

The review is a design review: it checks the specified computation and its acceptance, not a measured PCMF prototype. A design element is accepted only if it has a concrete data/algorithm path, a cost allocation, and a pass/fail gate. The authors did not approve their own design; the four roles are independent, and the implementation must later pass an independent validator.

## Design verdict

| Requirement | PCMF design response | Design verdict |
|---|---|---|
| 1. Little data | Continuous field of at most 20 canonical cycles / 300 key poses / 2 MB; 95% coverage grid; quality-vs-clips and leave-one-clip-out | Accepted for prototype; data gate must be demonstrated |
| 2. 100 characters <=1.5 ms | Shared field; O(Kd + Jd) evaluation; one FK; one contact pass; no per-tick allocation; LOD/stagger; 15 us allocation | Conditionally accepted; benchmark and p95/p99 gate required |
| 3. Physics authority | Kernel-predicted, force-limited query; kernel contact/force authoritative; phase proposal, not veto; one writer per quantity | Accepted; authority/input-off/backend-swap tests required |
| 4. Force feedback | Contract v2 force/impulse/load channels; filtered pose/phase response; no displacement | Accepted; causal force-step test required |
| 5. Terrain | Support plane, step height, normal in the field and solve; foot roll, lean, pelvis, reach | Accepted; terrain matrix required |

**Verdict: approved for a bounded implementation prototype, not for production and not as a measured result.**

## Why the design is coherent

- **One query source.** The kernel generates the state, contact schedule, force plan, and reachable trajectory. The animation does not invent a future from input.
- **One contact solve.** The field gives a base pose; the solve projects it onto anchors, support planes, reach, root height, torso/aim, and force response. Sliding, contact, and IK are constraints of one problem.
- **One body writer.** The kernel owns position, velocity, facing, and vertical height. The PCMF writes pose and a phase proposal; the report cannot move the body.
- **Force is a pose/phase input.** Per-limb force changes lean, pelvis, knee, foot roll, swing, and phase rate. It never writes a root position.
- **Compact data.** A small canonical field with a coverage grid and style anchors replaces per-character database search. Terrain and morphology change constraints and parameters, not the amount of stored motion.
- **Predictable cost.** Weights are O(K), pose decode O(Jd), contact solve O(L x iterations), one FK. The 100-character budget is an allocation with explicit stage gates, not a hope.

## Risks and required evidence

| Risk | Why it matters | Required evidence |
|---|---|---|
| Field coverage/quality | A compact field can look repetitive or miss a style/direction | Coverage grid, quality-vs-clips, leave-one-clip-out, blind A/B |
| Weight/phase continuity | Top-k weights or phase warps can pop at control boundaries | Phase/weight continuity probes; no pose or contact-step at transitions |
| Contact solve stability | Conflicting anchors, reach, torso/aim, and root height can oscillate | Fixed iteration/order; bounded residuals; no oscillation in golden scenes |
| Force feedback loop | Pose -> force -> body -> pose can self-excite | Force-step causality; low-pass/deadband; no body displacement outside kernel force |
| 100-character budget | Search or multi-pass poses can blow the frame | Shared field; one FK; no allocation; p95/p99 crowd benchmark |
| Terrain/moving support | A support-plane switch can pop the root or foot | Slope/stair/rough/moving-platform matrix; bounded slip/penetration/lean |
| Determinism | Jobs/LOD can change results | Same inputs/field -> same pose/report; fixed reduction order |

## Approval conditions

The prototype is accepted only when all of the following hold:

1. **Data gate:** at most 20 cycles / 300 key poses / 2 MB; 95% coverage; quality within the declared review delta; quality-vs-clips and leave-one-clip-out reported.
2. **Performance gate:** 100 high-precision characters, animation CPU <=1.5 ms at p95 and <=2.0 ms at p99 on a named host at a declared LOD; 15 us/character; one FK; no per-tick allocation; shared field.
3. **Authority gate:** input-off and backend-swap leave the kernel state unchanged; the animation cannot write canonical position/velocity/facing/height; a valid kernel contact is not vetoed by a phase proposal.
4. **Force gate:** a per-leg force step changes pose/phase within a bounded latency and does not move the body except through the kernel's own force; no oscillation.
5. **Terrain gate:** flat, 12/22/32 degree slopes, 0.18 m stairs, platform, ridge/beam, rough, moving platform; bounded absolute anchor slip, penetration, floating, reach, lean; no teleport or limb stretch.
6. **Independence gate:** golden scenes, A/B, blind visual review, and an independent validator who did not write the PCMF.

## Status

This is a design approval for implementation. No PCMF prototype, 100-character benchmark, or final quality result is claimed here. The kernel is implemented and verified; the PCMF is the target animation architecture. The reference Motion Matching demo remains a baseline for comparison and is not the target.

## Related documents

- [Motion adaptation](MotionAdaptation.md): full PCMF specification and computation.
- [Positioning](Positioning.md): claim boundary and target architecture.
- [Overview](Overview.md): layers and ownership.
- [Kernel](Kernel.md): physical state and target coupling contract.
- [Coupling](Coupling.md): query/report v2 and schedule.
- [Latency](Latency.md): predictor-corrector.
- [Performance budget](../Reference/PerformanceBudget.md): kernel measurements and PCMF budget.
