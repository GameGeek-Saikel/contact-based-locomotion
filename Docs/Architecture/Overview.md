# System overview

CBL has three logically separate parts. The kernel solves body displacement. The animation runtime solves pose and ground contact. The coupling layer defines the contract, schedule, and error accounting between them.

The kernel is the project's contribution and the displacement authority. The animation runtime in the reference demo is a borrowed Motion Matching, foot-lock, and grounding stack; a host may replace it. The coupling layer is the boundary that makes the replacement testable. See [Positioning](Positioning.md) for the claim boundary.

| Layer | Responsibility | Code | Status |
|---|---|---|---|
| Kernel | Canonical state, authority, contact budget, friction, impulses, collide-and-slide | `Cbl/` | CBL contribution |
| Animation | Motion Matching, transitions, foot lock, ground rebase, pose evaluation | `Animation/`; the demo adapter is in `Demo/Animation` | Borrowed demo baseline |
| Coupling and bridge | `MotionQuery` / `MotionReport` / `MotionLedger`, fixed tick, one-tick latch, fallback | `Cbl/Core/Coupling`; the bridge is in `Bridge/` | CBL contribution |

The contract types are installed with the kernel because they are part of the stable C ABI. That is a packaging decision, not a merge of the layers: the coupling layer owns the boundary and is tested as a separate contract. The animation layer is replaceable; the kernel does not include the animation runtime.

## Ownership

Each quantity has one writer.

| Quantity | Writer | Readers | Latency |
|---|---|---|---|
| Body position, velocity, facing | Kernel | Animation, Coupling, render | Current tick |
| Body height | Kernel, through the host containment sweep and ground follow | Animation, Coupling | Current tick |
| Contact plane, normal, friction | Kernel | Animation, Coupling | Current tick |
| Skeleton pose, joint transforms | Animation | Render, shape snapshot, Coupling | Current tick |
| Foot anchors, foot phase | Animation | Kernel, Coupling | 1 tick |
| Root delta | Animation | Coupling | 1 tick |
| Future trajectory | Intent or Kernel | Animation, Coupling | Current tick |
| Coupling mode | Coupling | Kernel, Animation | Current tick |
| Tick time | Scheduler | All layers | Current tick |

## Tick data flow

Current latched pipeline:

```text
tick N
  input -> MotionIntent + traction request
  steering intent -> AuthorityGrant arbitration
  movement authority -> body velocity, support foot
  support constraint -> requested body velocity
  Kernel.Step(state N-1, contact snapshot N-1) -> state N
  MotionQuery = { state N, trajectory, support planes }
  Animation.Tick(MotionQuery) -> raw pose N + MotionReport N
  Coupling.Latch(MotionReport N) -> served at tick N+1
  Coupling.Reconcile(MotionQuery, MotionReport N, ledger)
    -> HeightRequest + PoseAdjustment
  Animation.Apply(PoseAdjustment) -> final pose N
  write shape snapshot N
```

The report latch is the current latency compromise, not an architectural invariant. The target predictor-corrector schedule is in [Latency](Latency.md).

## Design rules

- Input produces a `MotionIntent` and a traction request. It never writes displacement.
- Only the kernel integrates body displacement.
- Cross-layer data is POD, fixed capacity, and expressed in one quantized domain.
- Animation writes pose, foot anchors, and root delta. Kernel writes body state and contact geometry.
- Coupling keeps the authority mode, residual, latch, and fallback state. It does not write body state or pose.
- The kernel does not link the animation runtime. A host may replace the animation layer without changing the kernel contract.
- Authority mode switches use hysteresis. A switch tick writes one mode.
- Render interpolation acts on the final pose. Gameplay reads the tick snapshot.
- Borrowed components are labeled as borrowed, never as CBL contributions. See [Borrowed components](../Reference/BorrowedComponents.md).

## Related documents

Start with [Positioning](Positioning.md), then [Kernel](Kernel.md), [Animation](Animation.md), [Coupling](Coupling.md), and [Frame pipeline](FramePipeline.md). The target latency design is in [Latency](Latency.md); the target animation adaptation design is in [Motion adaptation](MotionAdaptation.md). Performance targets are in [Performance budget](../Reference/PerformanceBudget.md).
