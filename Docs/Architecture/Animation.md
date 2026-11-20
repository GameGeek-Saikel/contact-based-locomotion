# Animation layer

The animation layer is the **physics-coupled motion field (PCMF)**. It consumes the kernel query and produces pose, a phase proposal, anchors, and a report. It does not write body state. This page is the layer summary; the full representation, equations, data construction, and validation are in [Motion adaptation](MotionAdaptation.md).

The `Animation/` backend is a borrowed Motion Matching baseline used to keep the reference demo playable. It is a replaceable backend, not the target architecture. Its implementation notes remain in [Animation runtime](../Implementation/AnimationRuntime.md); they are reference material, not the design.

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

The kernel remains the only body writer. The PCMF phase is a proposal; kernel contact and force are authoritative. The coupling layer predicts and corrects; it does not become a second writer.

## Inputs

The query is solver-authored and contains:

- canonical body state: position, velocity, facing, height, contact summary;
- a reachable, force-limited trajectory with saturation flags;
- per-limb phase/contact, normal/tangential force, impulse, load share, traction, windup, and slip;
- support planes with point, normal, surface velocity, friction, and confidence;
- environment height/step data and an aim/torso target;
- mode, epoch, and freshness.

Host hints (style, search tags, playback hints) are a separate non-physical block.

## Field and solve

The field is a compact set of phase-parameterized primitives evaluated by continuous weights in a control space (body speed, yaw rate, lateral velocity, phase/phase rate, support normal, step height, path, aim, per-limb load/force, style). It is not a frame database search.

The solve:

1. blends the base pose, contact schedule, and foot/root targets;
2. projects the pose onto world anchors, support planes, joint limits, reach, root height, torso/aim, and force response;
3. rolls the foot, shifts the pelvis, and leans the body from the support/force state;
4. applies a bounded transition offset;
5. evaluates one FK and writes the report.

The solve is deterministic, allocation-free after initialization, and does not run separate foot-lock, display-grounding, and ground-rebase passes.

## Outputs

The report carries:

- final pose and one FK;
- per-limb phase proposal and contact confidence;
- stable world anchors, plant/release events, and absolute anchor slip;
- actual root travel/delta, not authored speed times playback;
- force-response offsets and quality flags;
- prediction/correction validity for the coupling layer.

The report never writes canonical state. A bounded pose correction is applied before the shape snapshot; a contact/force correction is sent to the next kernel step.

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

The target is 15 us/character and 1.5 ms for 100 high-precision characters at 60 Hz, animation CPU. The field is shared; characters use LOD, one FK, one contact pass, no per-tick allocation, and deterministic job stagger. See [Performance budget](../Reference/PerformanceBudget.md).

## Status

The PCMF is specified and approved for a bounded implementation prototype; it is not a measured result yet. The current Motion Matching backend is a borrowed baseline for comparison. The paper states the same boundary.
