# System overview

CBL has three logically separate parts. The kernel solves horizontal body displacement and contact support. The animation runtime solves pose and ground contact. The coupling layer defines the contract, schedule, and error accounting between them.

The kernel is the project's contribution and the horizontal/contact displacement authority. The animation runtime in the reference demo is a borrowed Motion Matching, foot-lock, and grounding stack; a host may replace it. The coupling layer is the boundary that makes the replacement testable. The reference demo is not fully physical in every axis: vertical height is a host ground-follow path and the animation stack does not meet the five owner requirements. See [Positioning](Positioning.md) and [Animation system review](AnimationSystemReview.md).

| Layer | Responsibility | Code | Status |
|---|---|---|---|
| Kernel | Canonical state, authority, contact budget, friction, impulses, collide-and-slide | `Cbl/` | CBL contribution |
| Animation | Motion Matching, transitions, foot lock, ground rebase, pose evaluation | `Animation/`; the demo adapter is in `Demo/Animation` | Borrowed demo baseline |
| Coupling and bridge | `MotionQuery` / `MotionReport` / `MotionLedger`, fixed tick, one-tick latch, fallback | `Cbl/Core/Coupling`; the bridge is in `Bridge/` | CBL contribution |

The contract types are installed with the kernel because they are part of the stable C ABI. That is a packaging decision, not a merge of the layers: the coupling layer owns the boundary and is tested as a separate contract. The animation layer is replaceable; the kernel does not include the animation runtime.

## Ownership

Each quantity has one nominal writer, but the reference demo has explicit boundary exceptions. The review in [Animation system review](AnimationSystemReview.md) records the evidence.

| Quantity | Nominal writer | Current boundary in the reference demo | Latency |
|---|---|---|---|
| Body position, velocity | Kernel | Horizontal position/velocity are kernel-written in the fused default; vertical terrain height is a host containment/ground-follow snap; several host paths (sprint Lean, windup hold, forced launch, brake impulse, auto-resync) write velocity/impulse outside the contact solve | Current tick |
| Body facing / yaw | Not in `CanonicalState` | Host/animation-owned (`Movement.Yaw`); root-motion turn clips can write it | Current tick |
| Body height | Kernel, through the host containment sweep and ground follow | Host ground-follow, not a contact impulse; a stair is a one-tick 0.18 m state jump | Current tick |
| Contact plane, normal, friction | Kernel | Kernel support planes; the animation display grounding uses separate scene raycasts | Current tick |
| Skeleton pose, joint transforms | Animation | Animation runtime, coupling pose offset, upper-body twist, pivot/secondary locks, display grounding | Current tick |
| Foot anchors, foot phase | Animation | Authored phase is projected to `AnimGaitState`; the kernel uses it as a hard force gate (`Stance = Supported && authoredSupport`) | 1 tick |
| Root delta | Animation | Report delta; two ledgers exist, one disabled; `BalanceProjection` is not a CoM | 1 tick |
| Future trajectory | Intent or Kernel | Kinematic host predictor from steering/gait target, not a force-limited kernel prediction | Up to ~0.1 s stale |
| Coupling mode | Coupling | `Blended` hardcoded in the real query; `Coupled` has no consumer; `HeightRequest` is unused | Current tick |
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

- Input produces a `MotionIntent` and a traction request. It never writes horizontal displacement in the fused path.
- The kernel integrates horizontal body displacement and contact support. **Current boundary:** the host containment sweep writes vertical terrain height, and several accounted host paths write velocity/impulse outside the contact solve. The target moves the height plan and those paths into the kernel contract.
- Facing is not in `CanonicalState`; it is host/animation-owned in the reference demo. The target adds it to the kernel contract or an explicit authority field.
- Cross-layer data is POD, fixed capacity, and expressed in one quantized domain.
- Animation writes pose, foot anchors, and root delta. Kernel writes body state and contact geometry. **Current boundary:** animation phase can veto a valid kernel contact for a tick; the target makes phase a proposal, not a hard force gate.
- Coupling keeps the authority mode, residual, latch, and fallback state. It does not write body state or pose. **Current boundary:** the real query hardcodes `Blended`; `Coupled` and `HeightRequest` are unconsumed; the production path bypasses the served report.
- The kernel does not link the animation runtime. A host may replace the animation layer without changing the kernel contract.
- Authority mode switches use hysteresis. A switch tick writes one mode.
- Render interpolation acts on the final pose. Gameplay reads the tick snapshot.
- Borrowed components are labeled as borrowed, never as CBL contributions. See [Borrowed components](../Reference/BorrowedComponents.md).
- The animation system is not approved against the five owner requirements; the physics-coupled motion field is conditionally approved for a prototype. See [Animation system review](AnimationSystemReview.md).

## Related documents

Start with [Positioning](Positioning.md), then [Kernel](Kernel.md), [Animation](Animation.md), [Coupling](Coupling.md), and [Frame pipeline](FramePipeline.md). The target latency design is in [Latency](Latency.md); the target animation adaptation design is in [Motion adaptation](MotionAdaptation.md); the independent animation review and PCMF approval are in [Animation system review](AnimationSystemReview.md). Performance targets are in [Performance budget](../Reference/PerformanceBudget.md).
