# System overview

CBL has three parts. The kernel solves body displacement. The animation runtime solves pose and ground contact. The coupling layer defines the contract, schedule, and error accounting between them.

| Layer | Responsibility | Code |
|---|---|---|
| Kernel | Canonical state, authority, contact budget, friction, impulses, collide-and-slide | `Cbl/` |
| Animation | Motion Matching, transitions, foot lock, ground rebase, pose evaluation | `Animation/`; the Demo adapter is in `Demo/Animation` |
| Coupling | `MotionQuery` / `MotionReport` / `MotionLedger`, fixed tick, one-tick latch, fallback | `Cbl/Core/Coupling`; the bridge is in `Bridge/` |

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

## Design rules

- Input produces a `MotionIntent` and a traction request. It never writes displacement.
- Only the kernel integrates body displacement.
- Cross-layer data is POD, fixed capacity, and expressed in one quantized domain.
- Animation writes pose, foot anchors, and root delta. Kernel writes body state and contact geometry.
- Coupling keeps the authority mode, residual, latch, and fallback state.
- Authority mode switches use hysteresis. A switch tick writes one mode.
- Render interpolation acts on the final pose. Gameplay reads the tick snapshot.

## Related documents

Start with [Kernel](Kernel.md), [Animation](Animation.md), [Coupling](Coupling.md), and [Frame pipeline](FramePipeline.md). Performance targets are in [Performance budget](../Reference/PerformanceBudget.md).
