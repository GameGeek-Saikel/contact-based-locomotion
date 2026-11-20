# PCMF acceptance gates

This page lists the acceptance gates for the physics-coupled motion field (PCMF). The PCMF is specified in [Motion adaptation](MotionAdaptation.md); these gates determine when a prototype is ready for review. No PCMF measurement is claimed here. The kernel is implemented and verified; the PCMF is a target design.

## Requirements

| Requirement | Design response | Gate |
|---|---|---|
| Good results from little data | Compact field of at most 20 cycles, 300 key poses, 2 MB; coverage grid | Quality-vs-clips and leave-one-clip-out within the declared quality delta; 95% coverage |
| 100 high-precision characters | Shared field, one FK, one contact pass, no per-tick allocation, LOD and staggered jobs | Animation CPU p95 at most 1.5 ms and p99 at most 2.0 ms on a named host at a declared LOD |
| Physics-authoritative continuity | Kernel-predicted, force-limited query; kernel contact/force authoritative; phase/plan proposal | Input-off and backend-swap leave kernel state unchanged; a phase proposal cannot veto a valid contact |
| Kernel force/impulse feedback | Per-limb normal/tangential force, impulse, load, traction, and slip in contract v2 | A force step changes pose/phase and does not move the body except through kernel force; no oscillation |
| Physical terrain response | Support frame, step height, surface normal, contact plan; foot roll, lean, pelvis, reach | Terrain matrix with bounded slip, penetration, floating, reach, and lean; no teleport or limb stretch |
| Determinism | Kernel fixed-point bitwise; PCMF decision-record replay | Same inputs and recorded decisions produce the same pose and report; LOD/plan/phase/mode recorded |
| Independent validation | Golden scenes, A/B, blind visual comparison, independent validator | Validator did not write the PCMF; results reproducible from the recorded inputs |

## Data gate

- At most 20 canonical cycles, 300 key poses, and 2 MB per field.
- Coverage grid over speed, yaw rate, lateral velocity, aim, support normal, step height, phase, load, and style; 95% of expected query cells valid.
- Quality-vs-clips and leave-one-clip-out within the declared quality delta.
- Discrete contact patterns; no fractional support; fallback cell for uncovered queries.

## Performance gate

- 100 characters, animation CPU p95 at most 1.5 ms and p99 at most 2.0 ms on a named host, declared LOD and quality.
- One FK per character per tick; one contact pass; zero steady-state allocations.
- One shared field at most 2 MB; per-character state at most 64 KB after compaction.
- The 1.5 ms is animation CPU only. The end-to-end crowd budget includes the kernel, coupling, probes, and pose apply; see [Performance budget](../Reference/PerformanceBudget.md).

## Authority gate

- Input-off and backend-swap leave the kernel state unchanged for the same contact input.
- The PCMF cannot write canonical position, velocity, facing, or height.
- Kernel contact/force is authoritative; an animation phase/plan proposal cannot veto a valid contact.
- A predicted support channel requires a valid plan, phase window, anchor, and confidence. Predicted impulse is capped and prediction debt is recorded.

## Force gate

- A per-limb force step changes pose/phase within a bounded latency.
- The body does not move except through the kernel's own force; the correction does not add net energy.
- No oscillation or self-excitation; filtered, deadbanded response.
- A force response is a pure function of the recorded query/decision set.

## Terrain gate

- Flat, 12/22/32-degree slopes, 0.18 m stairs, platform, ridge/beam, rough ground, and moving platform.
- Bounded absolute anchor slip in the contact frame or 3D, normalized by foot length or stride.
- Bounded penetration, floating, reach error, body/pelvis lean, foot roll, and display-root continuity.
- Multi-point foot frame for stairs, ridges, and roll; lowest-support root height with reach clamp.

## Continuity and determinism

- Contact survives transitions and turns; no force hole, foot snap, phase flicker, or double display-root offset.
- A contact transition without a validated plan is reported as a one-tick hole.
- Replay includes predicted report/plan, phase/plan epoch, LOD/mode, anchors, and prediction debt.
- Kernel fixed-point is bitwise; the closed PCMF loop is replay-deterministic by decision record, not cross-platform bitwise.

## Status

The PCMF is specified for a bounded implementation prototype. The kernel is implemented and verified. The reference Motion Matching/foot-lock/grounding backend is a comparison baseline and is not evidence for the PCMF. See [Status](Status.md) for the single status matrix.

## Related documents

- [Motion adaptation](MotionAdaptation.md): PCMF representation and computation.
- [Claim boundary](ClaimBoundary.md): physical vs accounted channels.
- [Phase model](PhaseModel.md), [contact plan](ContactPlan.md), [contract v2](ContractV2.md), [field asset](FieldAsset.md).
- [Status](Status.md): status matrix.
- [Performance budget](../Reference/PerformanceBudget.md).
