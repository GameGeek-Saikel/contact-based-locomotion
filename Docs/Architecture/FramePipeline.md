# Frame pipeline

## Stage order

```text
render frame
  input sample
  fixed tick loop
    tick N
      1. Input          -> MotionIntent + traction request
      2. Steering       -> state intent with world direction and turn rate
      3. Authority      -> AuthorityGrant arbitration
      4. Movement       -> body velocity, support foot, contact time
      5. Support        -> requested body velocity
      6. Kernel.Step    -> state N from state N-1 and contact snapshot N-1
      7. Query          -> MotionQuery from state N, trajectory, supports
      8. Animation      -> raw pose N + MotionReport N
      9. Coupling       -> latch report N, reconcile -> HeightRequest + PoseAdjustment
     10. Pose.Apply     -> ground rebase + foot lock -> final pose N
     11. Snapshot       -> shape and contact snapshot N
  render interpolation of final pose N-1 and N
```

Input produces intent and a traction request. It never writes horizontal displacement. The movement-authority state holds body velocity and the support foot; the support constraint turns the input target and foot motion into a requested velocity. The kernel solve writes the horizontal canonical state. **Current boundary:** the host containment sweep writes vertical terrain height after the step, several host paths write velocity/impulse outside the solve, facing is host/animation-owned, and animation phase can gate force. The target removes these paths; see [Animation system review](AnimationSystemReview.md).

## Frequencies

| Stage | Frequency |
|---|---|
| Input sampling | Event-driven |
| Intent and authority | Physics tick |
| Kernel step | Physics tick, 60 Hz by default |
| Motion Matching search | 30 Hz by default; configurable |
| Pose evaluation | Physics tick |
| Foot lock and ground rebase | Physics tick |
| Render | Variable rate, interpolated |

Search and pose are separate. A search tick can select a frame while every physics tick still advances and evaluates the pose.

## One-tick semantics

| Data | Produced | Applied |
|---|---|---|
| `MotionReport N` | Animation, tick N | Kernel, tick N+1 |
| `HeightRequest N` | Coupling, tick N | Kernel, tick N+1 |
| Contact snapshot N | Kernel, tick N | Kernel, tick N+1 |
| Final pose N | Animation, tick N | Render, tick N |

The first tick has an empty report. A stale report invalidates anchors, and the kernel falls back to its own contact data.

This table describes the current latched pipeline. The target replaces the stale report with a predicted current-tick report and corrects against the actual report in the same frame; see [Latency](Latency.md). The contact snapshot latency is a separate, lower-priority target.

## Rendering interpolation

A host that renders faster than the tick rate must:

- Interpolate position, facing, and skeleton pose between final pose N-1 and N.
- Smooth the camera on render frames.
- Fire animation events on ticks.
- Read gameplay state from the tick snapshot.

The reference demo steps at a fixed 60 Hz with `--fixed-dt` and renders the latest tick pose after the accumulator catches up. It does not interpolate the pose. The pose, camera, probes, screenshots, and replay then read the same tick snapshot, which keeps frame-by-frame reproduction simple. This is a host choice, not a contract requirement.

## Replay

Kernel replay frames store the tick, input, and state hash. Animation replay restores the selected frame, pose history, transition state, foot-lock state, and root ledger.

## Fused demo order

The default demo runs the animation Lab and the kernel in one loop:

```text
input -> MergeInputSnapshot -> MotionIntent -> steering -> Arbitrate
  -> gait speed and stance
  -> contact force split (T, R, F_body)
  -> Kernel.Step
  -> ground follow
  -> MotionQuery -> Animation.Tick
  -> Coupling reconcile and latch
  -> pose offset -> display root
  -> FootGrounding
  -> contact sample and probe offsets for the next tick
```

The kernel is the only writer of horizontal body position; vertical height is a host ground-follow path in the reference demo. Only contact force that carries weight, minus ground resistance, can accelerate the body horizontally. Animation reads the same tick state and the previous tick's contact. Contact data and `MotionReport` cross the layer boundary with a one-tick latch in the current pipeline; the production path bypasses the served report. The target is in [Latency](Latency.md); the current-boundary evidence is in [Animation system review](AnimationSystemReview.md).

## Surface velocity

A stance foot moves backward relative to the body. The host writes `ContactCold::SurfaceVelocity` for each stance probe as the reverse of that relative velocity. The kernel then applies friction to the real foot-to-ground slip. When the foot matches the stride, friction is zero; when the body moves faster than the stride, friction pulls the speed difference back within the friction cone.

Without this term, rigid-body friction treats the whole body as sliding on the ground and removes walking speed at `mu * N * dt`. A swing foot has no stance phase and uses a static surface.

## Degradation order

| Order | Degradation |
|---|---|
| 1 | Motion Matching search rate or candidate count |
| 2 | Distant-character IK |
| 3 | Pose reuse |
| 4 | Shared pose |

Physics steps and near-character foot lock keep their fixed rate.

For the demo stage sequence, see [Demo architecture](../Implementation/DemoArchitecture.md). For authority modes and the ledger, see [Coupling](Coupling.md). For the kernel solve, see [Kernel](Kernel.md). For the target predictor-corrector schedule, see [Latency](Latency.md).
