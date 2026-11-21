# System overview

CBL has three logically separate layers. Ballistic flight, jump, fall, and landing impulse are out of scope. The target body is upright, yaw-only, and quasi-static for load: no CoM offset in dynamics, no inertia tensor, no pitch/roll, no falling/recovery, and no contact torque. The kernel owns horizontal/contact body state and the accounted height/facing/collision/display channels. The physics-coupled motion field (PCMF) owns pose, phase proposal, contact plan, anchors, and the report. The coupling layer owns the typed contract, tick order, prediction, correction, and ledger.

The kernel is the project's contribution and the only body-state writer. The PCMF is the target animation architecture; a host may replace it behind the contract. The coupling layer makes the replacement testable and is never a second body writer. Status is defined in [Status](Status.md).

| Layer | Responsibility | Code | Status |
|---|---|---|---|
| Kernel | Horizontal/contact state, accounted height/facing/collision, authority, contact budget, friction, impulse, energy | `Cbl/` | Core implemented; motion contract target |
| PCMF | Pose, phase proposal, contact plan, contact solve, force feedback | `Cbl/Animation/Pcmf/` prototype; reference backend in `Demo/Reference/Animation`/`Demo/Animation` | Prototype implemented; full gates specified |
| Coupling | `MotionQuery` / `MotionReport` / `MotionLedger`, tick order, prediction, correction, fallback | `Cbl/Coupling`; bridge in `Demo/Reference/Bridge/` | kernel path implemented; motion contract and scheduler layered |

The contract types are installed with the kernel because they are part of the stable C ABI. That is a packaging decision, not a merge of the layers: the coupling layer owns the boundary and is tested as a separate contract. The PCMF is replaceable; the kernel does not include the animation backend.

## Ownership

| Quantity | Writer | Accounting | Notes |
|---|---|---|---|
| Horizontal position/velocity | Kernel | Contact impulse; energy projection | Physical channel |
| Contact/support/force/impulse | Kernel | Per-loaded-limb CoP/support-polygon load; contact budget | Physical channel |
| Vertical height | Kernel height plan | Lift work `mg Δh`; no ballistic flight/jump/fall/landing | Accounted, not contact impulse |
| Facing/yaw | Kernel yaw controller | `ΔL = τ Δt`; turn cap | Accounted, not contact torque |
| Collision slide | Kernel | Normal impulse + kinematic slide | Accounted |
| Skeleton pose | PCMF | Bounded pose correction | Never body state |
| Phase proposal, contact plan, anchors | PCMF | Plan/phase epoch | Proposal; kernel contact authoritative |
| Plan slots | PCMF + coupling | Draft/commit, validity, lease | Only a committed plan is executable |
| Visible root | Pose/display stage | `PoseCorrection` + `DisplayRootResidual`; caps/ledger | Visible only; never canonical |
| Root delta / travel report | PCMF | Actual evaluated travel | Report, not body write |
| Trajectory/force envelope | Kernel | Solver-authored query; station interval clipped to authority | Not input-derived |
| Prediction/correction | Coupling | Debt ledger; bounded | Not a body writer |
| Tick time | Scheduler | Fixed tick | All layers |

The detailed channel table is in [Claim boundary](ClaimBoundary.md). The kernel query is solver-authored from canonical state and the physical/accounted envelope.

## Tick data flow

This is the only normative sequence. Every other sequence in the docs is a baseline or an example.

```text
tick N
  input -> MotionIntent + traction request
  steering intent -> AuthorityGrant arbitration
  authority -> contact program + support policy
  apply committed plan for N (committed at the end of N-1, or leased)
  TickKind = ReplanTick | LeaseTick
  Predict PredictedReport N* from report N-1, state N-1, applied plan
  validate N*: phase window, anchor/foothold, contact state, confidence;
  PreContactImpulse is a separate request
  Kernel.Step(state N-1, applied plan N, predicted contact N*) -> state N
  MotionQuery = { state N, reachable trajectory, contact/force,
                    supports, contact frames, environment, applied/proposed plan,
                    field/skeleton epoch, aim }
  PCMF: select contact pattern -> field weights -> base pose
        -> contact solve -> pose N
        on ReplanTick: draft plan N+1 -> validate
  MotionReport N = pose, phase proposal, draft/lease, anchors, travel, slip, visible root,
                     display residual
  Correct(predicted N*, actual N):
    pose correction before snapshot; contact/force correction next tick;
    prediction-debt ledger
  on ReplanTick, coupling commits plan N+1 at the boundary;
  on LeaseTick, carry/extend the lease (no draft, no commit)
  write shape snapshot N
```

The target has no production one-tick latch. The predictor serves the current report with a validity mask; the actual report corrects it. A fallback to the last actual report is explicit. Contact prediction is `Confirmed`, `PlanConfirmedSpeculative`, or `UnpredictedTransition`; a plan-confirmed speculative contact may use a bounded pre-contact ramp, and an unpredicted transition records a hole with rate, impulse, and duration. See [Latency](Latency.md), [Phase model](PhaseModel.md), and [Contact plan](ContactPlan.md).

## Design rules

- Input produces a `MotionIntent` and a traction request. It does not write body state.
- The kernel writes horizontal/contact state; height/facing/collision are accounted channels, not extra contact impulses.
- Animation phase is a proposal. Kernel contact/force is authoritative; a phase report cannot veto a valid contact.
- Contact is discrete: the field selects a contact pattern; pose weights do not blend support bits into fractional contact.
- The PCMF writes pose, anchors, phase proposal, plan draft, and report; only the committed plan is executable, and it never writes canonical state.
- The display stage writes a bounded display-root residual and ledger; visible-root motion cannot write canonical state.
- The coupling layer transports data, commits the plan slot, and applies bounded corrections; it does not write body state or pose.
- Cross-layer data is POD, fixed capacity, and validated.
- The kernel does not link the animation backend. The PCMF includes the shared motion contract (whose base block uses the kernel scalar aliases) but does not include kernel state operations. A host may replace the PCMF without changing the kernel contract.
- Mode/plan/phase/LOD/prediction decisions are recorded for replay.
- Authority mode switches use hysteresis; a switch writes one mode/epoch.
- Borrowed components are comparison only. See [Borrowed components](../Reference/BorrowedComponents.md).
- The PCMF is specified for a bounded implementation prototype; production requires the gates in [PCMF acceptance gates](AnimationSystemReview.md).

## Related documents

- [Claim boundary](ClaimBoundary.md), [Status](Status.md).
- [Phase model](PhaseModel.md), [Contact plan](ContactPlan.md), [Motion contract](Contract.md), [Field asset](FieldAsset.md).
- [Kernel](Kernel.md), [Animation](Animation.md), [Motion adaptation](MotionAdaptation.md), [Coupling](Coupling.md), [Latency](Latency.md), [Frame pipeline](FramePipeline.md).
- [Performance budget](../Reference/PerformanceBudget.md).
