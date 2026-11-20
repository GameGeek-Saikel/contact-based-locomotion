# System overview

CBL has three logically separate layers. The kernel owns body state and physical contact. The physics-coupled motion field (PCMF) owns pose, phase proposal, anchors, and the animation report. The coupling layer owns the typed contract, schedule, prediction, correction, and ledger between them.

The kernel is the project's contribution and the only body-state writer. The PCMF is the target animation architecture; a host may replace it behind the contract. The coupling layer makes the replacement testable and is never a second body writer.

| Layer | Responsibility | Code | Status |
|---|---|---|---|
| Kernel | Canonical state, authority, contact budget, friction, impulse, energy, collision, facing, vertical height | `Cbl/` | Core implemented; contract v2 target |
| PCMF | Pose, phase proposal, anchors, contact-constrained solve, force feedback | `Animation/` target; a reference backend is borrowed | Target architecture |
| Coupling and bridge | `MotionQuery` / `MotionReport` / `MotionLedger`, fixed tick, prediction, correction, fallback | `Cbl/Core/Coupling`; bridge in `Bridge/` | Contract implemented; v2 target |

The contract types are installed with the kernel because they are part of the stable C ABI. That is a packaging decision, not a merge of the layers: the coupling layer owns the boundary and is tested as a separate contract. The PCMF is replaceable; the kernel does not include the animation runtime.

## Ownership

Each quantity has one writer.

| Quantity | Writer | Readers | Latency |
|---|---|---|---|
| Body position, velocity, facing, height | Kernel | PCMF, coupling, render | Current tick |
| Contact plane, normal, friction, support | Kernel | PCMF, coupling | Current tick |
| Per-limb force, impulse, load, traction, slip | Kernel | PCMF, coupling | Current tick |
| Skeleton pose, joint transforms | PCMF | Render, shape snapshot, coupling | Current tick |
| Foot anchors, phase proposal | PCMF | Kernel (proposal), coupling | 1 tick or predicted |
| Root delta / travel report | PCMF | Coupling | 1 tick or predicted |
| Future trajectory / force envelope | Kernel | PCMF, coupling | Current tick |
| Coupling mode, prediction, correction | Coupling | Kernel, PCMF | Current tick |
| Tick time | Scheduler | All layers | Current tick |

The kernel query is solver-authored: it is generated from the canonical state and the physical envelope, not reconstructed from an input target. The PCMF phase is a proposal; the kernel's contact and force state is authoritative.

## Tick data flow

```text
tick N
  input -> MotionIntent + traction request
  steering intent -> AuthorityGrant arbitration
  authority -> contact program + support policy
  Kernel.Step(state N-1, contact/force plan) -> state N
  MotionQuery v2 = {
    state N, reachable trajectory, per-limb force/contact,
    support planes, environment, aim, mode/epoch
  }
  PCMF.Evaluate(query N) -> base pose + contact plan
  PCMF.Solve(contact constraints, force response) -> pose N
  PCMF.Report(N) -> phase proposal, anchors, travel, slip, quality
  Coupling.Predict(report N) -> report N* used by the next kernel step
  Coupling.Correct(predicted N*, actual N)
    -> bounded pose correction + next contact/force correction
  write shape snapshot N
```

The target has no production one-tick latch. The predictor serves the current report with a validity mask; the actual report corrects it after the pose is evaluated. A fallback to the last actual report is explicit and observable. See [Latency](Latency.md).

## Design rules

- Input produces a `MotionIntent` and a traction request. It does not write body state.
- The kernel writes position, velocity, facing, vertical height, contact geometry, force, and impulse.
- Vertical height is a contact/step plan, not a host ground-follow snap.
- Animation phase is a proposal. Kernel contact/force is authoritative; a phase report cannot veto a valid contact.
- The PCMF writes pose, foot anchors, and a phase proposal; it never writes canonical state.
- The coupling layer transports data and bounded corrections. It does not write body state or pose.
- Cross-layer data is POD, fixed capacity, and expressed in one quantized domain.
- The kernel does not link the animation runtime. A host may replace the PCMF backend without changing the kernel contract.
- Authority mode switches use hysteresis. A switch tick writes one mode and a new mode epoch.
- Render interpolation acts on the final pose. Gameplay reads the tick snapshot.
- Borrowed components are labeled as borrowed, never as CBL contributions. See [Borrowed components](../Reference/BorrowedComponents.md).
- The PCMF design is approved for a bounded implementation prototype; production requires the gates in [Animation system review](AnimationSystemReview.md).

## Related documents

Start with [Positioning](Positioning.md), then [Kernel](Kernel.md), [Animation](Animation.md), [Motion adaptation](MotionAdaptation.md), [Coupling](Coupling.md), and [Frame pipeline](FramePipeline.md). The target latency design is in [Latency](Latency.md); the design review and approval conditions are in [Animation system review](AnimationSystemReview.md). Performance targets are in [Performance budget](../Reference/PerformanceBudget.md).
