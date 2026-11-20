# Animation layer

The animation layer is the **physics-coupled motion field (PCMF)**. It consumes the kernel query and produces pose, a phase proposal, anchors, and a report. It does not write body state. This page is the layer summary; the full representation, equations, data construction, and validation are in [Motion adaptation](MotionAdaptation.md).

The target PCMF module is `Animation/PCMF/`. The borrowed Motion Matching baseline lives in `Animation/`/`Demo/Animation` and is used only to keep the reference demo playable; it is a replaceable backend, not the target architecture. Its implementation notes remain in [Animation runtime](../Implementation/AnimationRuntime.md); they are reference material, not the design.

## Role

```text
Kernel query v2
  state, reachable trajectory, contact/force, supports, environment, aim
        |
        v
PCMF
  field weights -> base pose -> contact-constrained solve -> force response
        |
        v
MotionReport v2
  pose, phase proposal, anchors, root travel, absolute slip, quality
```

The kernel remains the only body writer. The PCMF phase/plan is a proposal; kernel contact and force are authoritative. The coupling layer predicts/validates/corrects; it does not become a second writer. See [Claim boundary](ClaimBoundary.md).

## Inputs

The query is solver-authored and contains:

- canonical body state: position, velocity, facing, height, contact summary;
- a reachable, force-limited trajectory with saturation flags;
- per-limb phase/contact, normal/tangential force, impulse, load share, traction, windup, and slip;
- support planes with point, normal, surface velocity, friction, and confidence;
- environment height/step data and an aim/torso target;
- phase epoch/pattern, contact-plan id/footholds/confidence;
- mode, epoch, and freshness.

Host hints (style, search tags, playback hints) are a separate non-physical block.

## Field and solve

The field is a compact set of phase-parameterized primitives evaluated by continuous weights in a control space (body speed, yaw rate, lateral velocity, phase/phase rate, support normal, step height, path, aim, per-limb load/force, style), plus a **discrete contact pattern**. It is not a frame database search. The binary format/coverage is in [Field asset](FieldAsset.md); phase in [Phase model](PhaseModel.md); footholds in [Contact plan](ContactPlan.md).

The solve:

1. selects a contact pattern, then blends the base pose and foot/root targets;
2. projects the pose onto world anchors, support frames, joint limits, reach, lowest-support root height, torso/aim, and force response;
3. rolls the foot, shifts the pelvis, and leans the body from the support/force state;
4. applies a bounded transition offset;
5. evaluates one FK and writes the report.

The solve is deterministic, allocation-free after initialization, and does not run separate foot-lock, display-grounding, and ground-rebase passes.

## Outputs

The report carries:

- final pose and one FK;
- per-limb phase proposal and contact confidence;
- stable world anchors, plant/release events, contact-frame/3D absolute slip;
- actual root travel/delta, not authored speed times playback;
- contact plan/phase id, confidence, and prediction-debt fields;
- force-response offsets and quality flags;
- prediction/correction validity for the coupling layer.

The report never writes canonical state. A bounded pose correction is applied before the shape snapshot; a contact/force correction and prediction debt are sent to the next kernel step. Contact transitions without a valid predicted plan are reported one-tick holes.

## Force feedback

Per-limb normal/tangential force, impulse, load share, traction, windup, and slip drive:

- pelvis shift/roll, knee flexion, foot pitch/roll, torso lean;
- phase rate, foot placement timing, swing clearance, arm/torso counter-motion.

They never write root displacement. A force step must change pose/phase and must not move the body except through the kernel's own force. The response is filtered, deadbanded, and clamped.

## Terrain and morphology

Support normal, step height, and the future ground path enter the field and the solve. On a slope the plane is tilted; on a stair it is a tread; the foot rolls, the root/pelvis moves within reach, and the swing arc clears the edge. Rough and moving support are validation classes, not separate clip sets.

The interface is per limb. Two, four, six, or eight channels share phase, anchor, plane, and force semantics. Gait is data (phase offsets, duty factor, stride, support polygon). A non-humanoid asset needs a skeleton, a field prior, contact annotation, and a retarget map; the layer does not need a species branch.

## Backend contract

A backend implements one operation:

```text
Evaluate(const MotionQueryV2& query, PoseBuffer& pose) -> MotionReportV2
```

It has no kernel types, host globals, or direct kernel reads. The bridge is the only translator. Three backends should be testable: PCMF, the borrowed Motion Matching baseline, and a null/pose-hold backend. Swapping backends for the same contact input must not change the kernel state.

## Performance

The target is 15 us/character and 1.5 ms animation CPU for 100 high-precision characters at 60 Hz. The field is shared; characters use LOD, one FK, one contact pass, no per-tick allocation, and deterministic job stagger. This excludes the kernel/coupling/probes; the end-to-end crowd budget is in [Performance budget](../Reference/PerformanceBudget.md).

## Status

The PCMF is specified and approved for a bounded implementation prototype; it is not a measured result yet. The Motion Matching backend is a borrowed comparison baseline. The paper and [Status](Status.md) state the same boundary.
