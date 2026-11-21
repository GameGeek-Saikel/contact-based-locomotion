# Animation layer

The animation layer is the **physics-coupled motion field (PCMF)**. It consumes the kernel query and produces pose, a phase proposal, anchors, and a report. It does not write body state. The layer summary is below; the full representation, equations, data construction, and validation are in [Motion adaptation](MotionAdaptation.md).

The PCMF prototype module is `Cbl/Animation/Pcmf/`. The borrowed Motion Matching baseline lives in `Demo/Reference/Animation`/`Demo/Animation` and is used only to keep the reference demo playable; it is a replaceable backend, not the target architecture. Its implementation notes remain in [Animation runtime](../Implementation/AnimationRuntime.md); they are reference material, not the design.

## Role

```text
Motion query
  state, reachable trajectory, contact/force, supports, environment, aim
        |
        v
PCMF
  field weights -> base pose -> contact-constrained solve -> force response
        |
        v
MotionMotion report
  pose, phase proposal, anchors, root travel, absolute slip, quality
```

The kernel remains the only body writer. The PCMF phase/plan is a proposal; kernel contact and force are authoritative. The coupling layer predicts/validates/corrects; it does not become a second writer. See [Claim boundary](ClaimBoundary.md).

## Inputs

The query is solver-authored and contains:

- canonical body state: position, velocity, facing, height, contact summary;
- a reachable, force-limited trajectory with saturation flags;
- per-limb phase/contact, normal/tangential force, impulse, load share, traction, windup, and slip;
- support planes with point, normal, surface velocity, friction, and confidence;
- per-point contact frames (frame id, plane id, sole-point index, point, normal, gradient);
- environment height/step data and an aim/torso target;
- phase epoch/pattern, applied/proposed plan ids, plan validity/lease, footholds/confidence;
- `FieldEpoch`, `SkeletonId`, mode, epoch, and freshness.

Host hints (style, search tags, playback hints) are a separate non-physical block.

## Field and solve

The field is a compact set of phase-parameterized primitives evaluated by continuous weights in a control space (body speed, yaw rate, lateral velocity, phase/phase rate, support normal, step height, path, aim, per-limb load/force, style), plus a **discrete contact pattern**. It is not a frame database search. The binary format/coverage is in [Field asset](FieldAsset.md); phase in [Phase model](PhaseModel.md); footholds in [Contact plan](ContactPlan.md).

The solve:

1. selects a contact pattern, then blends the base pose and foot/root targets;
2. on a `ReplanTick`, drafts and validates the next-tick plan; on a `LeaseTick`, carries the committed lease. The current tick uses the plan committed at the previous replan tick;
3. projects the pose onto world anchors, support frames, joint limits, reach, lowest-support root height, torso/aim, and force response;
4. rolls the foot, shifts the pelvis, and leans the body from the support/force state;
5. applies a bounded transition offset and a bounded display-root residual;
6. evaluates one FK and writes the report.

The solve is deterministic, allocation-free after initialization, and does not run separate foot-lock, display-grounding, and ground-rebase passes. The target has one display-residual stage downstream of the solve.

## Outputs

The report carries:

- final pose and one FK;
- per-limb phase proposal and contact confidence;
- stable world anchors, plant/release events, contact-frame/3D absolute slip;
- actual root travel/delta, not authored speed times playback;
- contact plan draft, applied/proposed plan ids, validity/lease, confidence, and prediction-debt fields;
- `DisplayRootResidual`, per-tick/per-plant cumulative ledger, caps, and flags;
- force-response offsets and quality flags;
- contact states, contact holes, and prediction/correction validity for the coupling layer.

The report never writes canonical state. A bounded pose correction and the display-root residual are applied before the shape snapshot; a contact/force correction and prediction debt are sent to the next kernel step. Only the committed plan is executable; a refresh keeps the plan active, and an unpredicted transition records a hole by rate, impulse, and duration. A plan-confirmed transition may use a bounded normal pre-contact ramp.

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
Evaluate(const MotionQuery& query, PoseBuffer& pose) -> MotionReport
```

It has no kernel types, host globals, or direct kernel reads. The bridge is the only translator. Three backends should be testable: PCMF, the borrowed Motion Matching baseline, and a null/pose-hold backend. The null backend has no plan source: it returns a held pose, `PlanState = NoPlan`, phase confidence 0, and no predicted force. The kernel then uses only confirmed contact and still completes the tick; this is an explicit no-plan fallback, not an invented plan. Bootstrap, field swap, and replay restore also start at confidence 0 until contact evidence exists. Swapping backends for the same contact input must not change the kernel state.

## Performance

The future planning reference is 15 µs/character and 1.5 ms field/solve animation CPU for 100 characters at 60 Hz. The field is shared; characters use LOD, one FK, one contact pass, no per-tick allocation, and deterministic job stagger. This excludes the planner, kernel/coupling/probes; the end-to-end planning reference is in [Performance budget](../Reference/PerformanceBudget.md). It is not a hard gate and no measured PCMF result is claimed.

## Status

The PCMF is implemented as a bounded humanoid prototype in `Cbl/Animation/Pcmf/`; it is not a measured production result. The binary field asset, coverage/quality gates, full terrain matrix, and performance claims remain specified. The Motion Matching backend is a borrowed comparison baseline. The paper and [Status](Status.md) state the same boundary.
