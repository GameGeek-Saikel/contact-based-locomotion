# Coupling

The coupling layer connects the kernel and the PCMF. It owns the typed contract, the fixed tick schedule, prediction and correction, the authority mode, and residual accounting.

It is the third logical layer and a CBL contribution. The contract types live in `Cbl/Core/Coupling` because they are part of the kernel's stable C ABI, but the layer is not a kernel subsystem: it defines the boundary and is tested as a separate contract. The runtime bridge is in `Bridge/`. It writes neither body state nor pose; it can request a bounded pose offset, release anchors, or send a bounded next-step contact/force correction.

## Contract

The contract has a semantic shape and a quantized transport form. `MotionQueryV2` and `MotionReportV2` are fixed-capacity, versioned extensions of the V1 layout. The full field table, units, frames, capacities, validation, pose transport, and determinism scope are in [Contract v2](ContractV2.md). The bridge converts axis order, space, and quanta.

### Downlink query

`MotionQueryV2` carries:

| Block | Content |
|---|---|
| Identity | `Tick`, `StateEpoch`, `Mode`, `ModeEpoch`, `DeltaMicroseconds`, flags |
| Body state | Position, velocity, facing, vertical height, yaw rate, grounded, contact count |
| Phase/plan | `PhaseEpoch`, `BodyPhase`, `LimbPhase[L]`, pattern id, `PlanId`, plan confidence |
| Reachable trajectory | Samples with position, velocity, facing, contact-phase mask, available acceleration/traction, required impulse, saturation flags |
| Per-limb physical data | Confirmed phase, contact ticks, normal/tangential force, propulsion impulse, load share, force charge/windup, contact lag, slip speed/ratio, available traction, authority scale, support polygon/CoP |
| Support planes | Point, normal, surface velocity, friction, normal force, load share, traction budget, anchor age, channel, flags |
| Environment | Footprints, heights, confidence |
| Aim/plan | Aim/torso target; per-limb contact plan/footholds/confidence; height-field window |
| Host | Style, search/playback hints (non-physical block) |

The query is solver-authored from the post-step canonical state and the physical envelope. It is not reconstructed from an input target. `StateTick`/`StateEpoch` lets the PCMF prove freshness; the host hint block is clearly separate from physical fields.

### Uplink report

`MotionReportV2` carries:

| Block | Content |
|---|---|
| Pose | Final joint transforms in a caller-owned fixed-capacity pose buffer; root; one FK |
| Phase/plan | Per-limb proposed phase, confidence, pattern/plan id, proposal-vs-confirmed flag, mismatch flags |
| Anchors | Stable world anchor while planted, anchor age, plant id, release reason, absolute anchor slip, per-plant maximum, foot travel |
| Displacement | Actual root delta/yaw and travel from the evaluated pose, not authored speed times playback |
| Force response | Applied force-to-pose offsets and phase-rate response |
| Correction/quality | Pose correction, next-step contact/force correction, prediction flags/age, prediction debt (impulse/energy), quality flags |

The report never writes canonical state. A bounded pose correction is applied before the shape snapshot; a contact/force correction is sent to the next kernel step.

Three quantities stay distinct:

| Field | Meaning | Use |
|---|---|---|
| `RootDelta` / `RootDeltaYaw` | Actual evaluated root displacement/yaw | Report and ledger; never a body write |
| `RootBoneYawOffset` | Root-bone yaw relative to bind pose | Pose-space only |
| Absolute anchor slip | Distance between current contact point and the plant point | Contact quality gate; not a rate |

`FootSlipRatio` is a speed diagnostic. The primary contact gate is absolute anchor slip, as specified in [Foot slip metric](SlipMetric.md).

### Transport

Position uses 1/4096 m, speed 1/65536 m/s, angle 1/65536 rad, direction, 15-bit fraction, ratios 15-bit fraction. Facing is a unit vector. `Bridge/MotionCoupling.*` performs the conversion. A schema version and layout checks guard the extension.

## Timeline

Target predictor-corrector schedule:

```text
tick N
  Coupling.Predict(report N-1, plan N-1, state N-1, intent N) -> report/plan N*
  validate N*: plan/phase window, anchor, confidence, impulse cap
  Kernel.Step(state N-1, predicted plan/contact N*) -> state N
  MotionQueryV2 N = solver-authored state + reachable trajectory + force/contact + plan/phase
  PCMF.Evaluate(query N) -> contact plan, base pose
  PCMF.Solve(contact constraints, force response) -> pose N
  MotionReportV2 N = actual pose, phase/plan, anchors, travel, slip
  Coupling.Correct(report N*, report N) -> pose correction + debt/next-step correction
  write shape snapshot N
```

The kernel sees a predicted current report/plan, not a one-tick-old report. The animation still runs after the kernel because it needs state N; the predictor fills the gap. A predicted support channel requires a valid plan, phase window, anchor, and confidence; predicted impulse is capped, and the difference is booked as prediction debt. The actual report corrects the prediction after the pose is evaluated.

| Data | Latency |
|---|---|
| `MotionReportV2` on the predicted path | 0 ticks (predicted), corrected after evaluation |
| `MotionReportV2` on the fallback path | 1 tick (last actual) |
| `ContactPlan` on the predicted path | 0 ticks (validated), fallback last valid |
| `MotionQueryV2` | 0 ticks |
| Contact snapshot | 0 ticks (current-tick probe/prediction; no stale latch) |

The first tick, teleport, rollback, mode switch, stale report, phase/plan change, contact transition/loss, or a large correction releases anchors, clears the ledger, and uses the last actual report. A contact transition without a valid predicted plan is a reported one-tick hole, not a hidden impulse.

## Scheduler

`CouplingScheduler` is the only execution point. Per tick:

| Step | Call | Semantics |
|---|---|---|
| 1 | `Predict(state N-1, report N-1, intent N, force plan N)` | Produce report N* with per-channel validity (`Stable`/`Uncertain`/`Fallback`) |
| 2 | `Serve()` | Return the predicted report to the kernel; no direct `GaitState` bypass |
| 3 | `Latch(report N)` | Publish the actual report for the next prediction/correction |
| 4 | `Reconcile(query N, report N*, report N, config)` | Mode hysteresis, absolute anchor error, bounded pose correction, next contact/force correction, ledger |

The predictor never invents contact. A planted foot with an unchanged anchor/plan/phase/confidence keeps its anchor; a swing foot stays swing; a contact transition is `Fallback` unless the plan explicitly confirms it. The corrector never adds energy or teleports the body; it caps predicted impulse and repays/clips prediction debt.

## Modes

| Mode | Body state | PCMF role |
|---|---|---|
| `Kernel` | Kernel | Pose only; no root offset |
| `Blended` | Kernel | Pose + bounded pose correction; no body write |
| `Decoupled` | Kernel | Pose only; diagnostics/debug |
| `Coupled` | Kernel | Removed. A bounded request needs an explicit consumer and a test; it is not a hidden displacement path. |

Mode switches use hysteresis; a switch tick writes one mode/epoch. External gameplay impulses, explosions, montage, clamber, ragdoll, and vehicles use an **external impulse grant** or an explicit authority handoff (freeze kernel, record external authority, resume with a state/teleport correction). Network: authoritative server/host; clients predict with the same predictor; reconcile by state/plan/phase epoch; rollback restores canonical state, plan/phase, anchors, prediction debt, LOD/mode. If the network model is not implemented, the docs do not claim it. See [Contract v2](ContractV2.md).

## Height

Vertical height is an **accounted support-height plan**, not a contact impulse. The kernel query carries the height plan/support planes and books lift work `mg Δh`; the PCMF uses the lowest support + reach-clamped root height. A compatibility `HeightRequest` may be produced for hosts without a height plan, but it is not a second body writer. See [Claim boundary](ClaimBoundary.md).

## Surface velocity

`DemoProbePosition::SurfaceVelocity` and `ContactCold::SurfaceVelocity` use the same meaning: the reverse of the foot's velocity relative to the body. The host writes it into the contact snapshot, and the kernel applies it to that probe's contact during the step. A moving platform uses the same field. A swing foot uses a static ground surface.

## Degradation

| Case | Behavior |
|---|---|
| Empty animation assets | Procedural pose; kernel keeps full authority; fallback flag |
| Empty field/backend | Hold pose; lower quality flags; keep the kernel step |
| Budget exceeded | Lower LOD/field top-k; keep the kernel step |
| Out-of-range data | Keep the last valid value; release anchors; quality flags |
| Teleport or rollback | Clear ledger, anchors, transitions; reseed prediction |
| Network correction | Kernel mode; release anchors; blend back |
| Stale report / phase/plan change | Release anchors; use last actual report; no stale pose correction |
| Contact transition without plan | One-tick hole; no predicted impulse; report/debt |
| Network/rollback | Restore state/plan/phase/anchors/debt/LOD/mode |

## Implementation

| File | Role |
|---|---|
| `Cbl/Core/Coupling/Contract.h` | Quantized V1 contract and versioned V2 extension |
| `Cbl/Core/Coupling/Scheduler.h` | `CouplingScheduler`: predict, serve, latch, reconcile, mode hysteresis |
| `Cbl/Core/Coupling/Coupling.h` | `AnimGaitState`, latch, pose-offset ledger |
| `Cbl/Core/Coupling/FootSlip.h` | Slip ratio diagnostic |
| `Bridge/MotionCoupling.*` | Query/report conversion and pose adjustment |

Tests cover contract layout/version/capacity/validation, pose buffer lifetime, freshness, plan/phase validity, impulse cap/debt, bounded correction, absolute anchor error, mode hysteresis, external handoff, anchor release, fallback, and replay. See [Contract v2](ContractV2.md) and [Frame pipeline](FramePipeline.md).
