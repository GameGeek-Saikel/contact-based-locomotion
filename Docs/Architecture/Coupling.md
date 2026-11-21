# Coupling

The coupling layer connects the kernel and the PCMF. It owns the typed contract, the fixed tick schedule, prediction and correction, the authority mode, and residual accounting.

It is the third logical layer and a CBL contribution. The contract types live in `Cbl/Coupling` because they are part of the kernel's stable C ABI, but the layer is not a kernel subsystem: it defines the boundary and is tested as a separate contract. The runtime bridge is in `Demo/Reference/Bridge/`. It writes neither body state nor pose; it can request a bounded pose offset, release anchors, or send a bounded next-step contact/force correction.

## Contract

The contract has a semantic shape and a quantized transport form. `MotionQuery` and `MotionReport` are fixed-capacity blocks in the same contract as the kernel layout. The PCMF boundary is a C++ boundary; the stable C ABI subset remains the kernel step/contact/arbitrate/snapshot/hash surface. The full field table, units, frames, capacities, validation, pose transport, and determinism scope are in [Motion contract](Contract.md). The bridge converts axis order, space, and quanta.

### Downlink query

`MotionQuery` carries:

| Block | Content |
|---|---|
| Identity | `Tick`, `StateEpoch`, `Mode`, `ModeEpoch`, `DeltaMicroseconds`, `FieldEpoch`, `SkeletonId`, flags |
| Body state | Position (1/4096 m), velocity, facing, vertical height, yaw rate, grounded, contact count, `SnapshotAge`, host probe/snapshot hash |
| Authority | Linear/angular authority, positive power budget, `BrakeAuthority` (1/65536 kg*m/s), channel gates |
| Phase/plan | `PhaseEpoch`, `BodyPhase`, `LimbPhase[L]`, pattern id, `AppliedPlanId`, `ProposedPlanId`, `PlanValidFrom/To`, `PlanLeaseTicks`, plan confidence |
| Reachable trajectory | Samples with position, velocity, facing, contact-phase mask, available acceleration/traction, required impulse, saturation flags |
| Per-limb physical data | Confirmed phase, contact ticks, normal/tangential force, propulsion impulse, load share, CoP, force charge/windup, contact lag, slip speed/ratio, available traction, authority scale, support polygon |
| Contact index | `ContactPointId`, `LimbId`, `SolePointIndex`, `FrameId`, `PlaneId`, loaded flag |
| Station authority | `FootVelocityMin/Max`, `FootVelocitySource`, `AuthorityTag`, authored fraction |
| Support planes | Point, normal, surface velocity, friction, normal force, load share, traction budget, anchor age, channel, flags; capacity 8 |
| Contact frames | Per sole point: frame id, plane id, sole-point index, point, normal, gradient; capacity 32 (8 limbs x 4 points) |
| Plan schedule | `SupportSchedule`, `FootholdCandidates[L][K]`, chosen footholds/contact frame ids, per-limb contact state, `ExpectedNormalImpulse`/`ExpectedLoadShare`, `PreContactImpulse`, plan flags |
| Environment | Footprints, heights, confidence |
| Aim | Aim/torso target; height-field window |
| Host | Style, search/playback hints (non-physical block) |

The query is solver-authored from the post-step canonical state and the physical envelope. It is not reconstructed from an input target. `StateTick`/`StateEpoch` lets the PCMF prove freshness; the host hint block is clearly separate from physical fields.

### Uplink report

`MotionReport` carries:

| Block | Content |
|---|---|
| Pose | Final joint transforms in a caller-owned fixed-capacity pose buffer; canonical root; `PoseRootOffset`/`PoseCorrection`; visible-root composition; one FK |
| Predicted report | Strict whitelist: contact state, anchor/foothold, support plane/frame id, phase/confidence, applied plan id/epoch, validity, reason bits; no pose/travel/slip/force/display/energy/angular |
| Phase/plan | Per-limb proposed phase, confidence, pattern id, `AppliedPlanId`, `ProposedPlanId`, `PlanDraft` with `PlanValidFrom/To`/lease, commit status, `PreContactImpulse`, mismatch flags |
| Anchors | Stable world anchor while planted, anchor age, plant id, release reason, absolute anchor slip, per-plant maximum, foot travel |
| Displacement | Actual canonical root delta/yaw and travel from the evaluated pose, not authored speed times playback |
| Display root | `DisplayRootResidual`, per-tick/per-plant cumulative ledger, caps, flags; display-only |
| Force response | Applied force-to-pose offsets and phase-rate response |
| Correction/quality | `PoseCorrection` (including `PoseRootOffset`), next-step contact/force correction, prediction flags/age, impulse debt `D`/`J_repay`, energy split and regen grant, contact states/holes, quality flags |

The report never writes canonical state. The visible root is `canonical_body_proxy + PoseCorrection + DisplayRootResidual`; `RootDelta` is canonical only and `PoseRootOffset` is reported separately. The total visible offset is capped per tick and per plant, replay records all components, and nothing is added back to canonical state or anchors. A contact/force correction is sent to the next kernel step.

Three quantities stay distinct:

| Field | Meaning | Use |
|---|---|---|
| `RootDelta` / `RootDeltaYaw` | Actual evaluated root displacement/yaw | Report and ledger; never a body write |
| `RootBoneYawOffset` | Root-bone yaw relative to bind pose | Pose-space only |
| Absolute anchor slip | Distance between current contact point and the plant point | Contact quality gate; not a rate |

`FootSlipRatio` is a speed diagnostic. The primary contact gate is absolute anchor slip, as specified in [Foot slip metric](SlipMetric.md).

### Transport

Position and root use 1/4096 m (20-bit signed fixed point, 12 fractional bits); speed and surface velocity 1/65536 m/s, angle 1/65536 rad, direction 15-bit fraction, ratios 15-bit fraction, brake authority 1/65536 kg*m/s. Facing is a unit vector. `Demo/Reference/Bridge/MotionCoupling.*` performs the conversion. A schema version, layout, and capacity checks guard the extension; 8 limbs x 4 sole contact points per limb is the per-point capacity.

## Timeline

Target predictor-corrector schedule:

```text
tick N
  apply the committed plan for N (committed at end of N-1, or leased)
  Coupling.Predict(report N-1, applied plan N, state N-1, intent N) -> report N*
  validate N*: plan/phase window, anchor/foothold, contact state, confidence, impulse cap
  Kernel.Step(state N-1, applied plan N, predicted contact N*) -> state N
  MotionQuery N = solver-authored state + reachable trajectory + force/contact + plan/phase
  PCMF.Evaluate(query N) -> pattern, base pose, contact solve -> pose N
    on ReplanTick: draft plan N+1, validate
  MotionReport N = actual pose, phase, draft (replan) or none (lease),
                     anchors, travel, slip, display residual
  Coupling.Correct(report N*, report N) -> pose correction + debt/next-step correction
    on ReplanTick: validate draft again and commit N+1 at the boundary
    on LeaseTick: carry/extend lease; no draft, no commit
  write shape snapshot N
```

The kernel sees a predicted current report, not a one-tick-old report, and a committed plan, never a draft. The animation still runs after the kernel because it needs state N; the predictor fills the report gap. A predicted support channel requires a valid committed plan, phase window, anchor or planned foothold, contact state, and confidence; predicted impulse is capped, and the difference is booked as prediction debt. The actual report corrects the prediction after the pose is evaluated.

| Data | Latency |
|---|---|
| `MotionReport` on the predicted path | 0 ticks (predicted), corrected after evaluation |
| `MotionReport` on the fallback path | 1 tick (last actual) |
| `TickKind` | `Replan` or `Lease`; recorded for every tick |
| `CommittedPlan` applied by the kernel | 0 ticks relative to its `PlanValidFrom`; committed at the last `ReplanTick`, or leased |
| `PlanDraft` for the next tick | Not applied; drafted on a `ReplanTick`, committed at that tick boundary |
| Lease extension | `LeaseTick` only; no draft/commit; `LeaseExtended` in replay |
| `MotionQuery` | 0 ticks |
| Contact snapshot | `SnapshotAge = 0` on a current probe/predicted snapshot; otherwise 1 tick (host snapshot) with explicit fallback |
| `DisplayRootResidual` | Display-only, same tick; replay-recorded |

A plan refresh keeps `PlanId`/`PhaseEpoch`, extends validity, and releases no anchors. A committed plan change releases anchors only for limbs whose support/foothold changed. The first tick, teleport, rollback, mode switch, stale report, contact loss, plan expiry, or a large correction releases anchors, clears the ledger, and uses the last actual report. A contact transition that the committed plan does not contain is an `UnpredictedTransition`; it records a contact hole (rate, impulse, duration), not a hidden impulse. A plan-confirmed transition may use a bounded normal pre-contact ramp.

## Motion scheduler

The target loop uses `MotionScheduler` in the same layer: `BeginTick` resolves the
current tick kind and the committed plan, `Predict` produces the strict predicted
report and pre-contact requests, `Reconcile` applies the bounded pose/contact
correction and updates debt/holes, and `CommitPlan` or `CarryLease` performs the only
plan-slot write. The one-tick `CouplingScheduler` latch remains the reference/fused-host
path and is a fallback, not a second plan writer.

## Scheduler

`CouplingScheduler` is the reference latch execution point. Per tick:

| Step | Call | Semantics |
|---|---|---|
| 1 | `ApplyPlan(N)` | Select the committed plan with `PlanValidFrom <= N < PlanValidTo`; a draft is rejected |
| 2 | `Predict(state N-1, report N-1, applied plan N, intent N)` | Produce report N* with per-channel validity (`Stable`/`Uncertain`/`Fallback`) and contact state |
| 3 | `Serve()` | Return the predicted report to the kernel; no direct `GaitState` bypass |
| 4 | `Latch(report N)` | Publish the actual report and display residual for the next prediction/correction |
| 5 | `Reconcile(query N, report N*, report N, config)` | Mode hysteresis, absolute anchor error, bounded pose correction, next contact/force correction, ledger |
| 6 | `CommitPlan(draft N+1)` on `ReplanTick`; `CarryLease()` on `LeaseTick` | Replan: validate against the corrected report and promote; refresh keeps id/epoch, change releases changed anchors. Lease: carry/extend, no draft/commit |

The predictor never invents an unplanned contact. A planted foot with an unchanged anchor/plan/phase/confidence keeps its anchor; a swing foot stays swing; a plan-confirmed plant may use a bounded normal pre-contact ramp; any other transition is `Fallback` plus a contact hole. The corrector never adds net positive work or teleports the body; it caps predicted impulse, respects brake authority for negative work, and repays/clips prediction debt.

## Plan slots and lease

The coupling layer is the sole plan committer and owns the two-slot handoff. A `ReplanTick` is a PCMF evaluation tick that drafts `N+1`; the coupling layer validates the draft against the corrected report and commits it at the tick boundary. A `LeaseTick` creates no draft and performs no commit: it carries or extends the committed lease under `LeaseExtended`. `PlanDraft` is produced only on a `ReplanTick` and is not executable. `CommittedPlan` is written atomically for `[N+1, N+1+H)` and is the only plan the kernel and predictor may apply. `AppliedPlanId` and `ProposedPlanId` make the handoff observable; `ProposedPlanId = 0` on a lease tick.

A committed plan remains valid through its lease, including pose ticks skipped by LOD. A lease tick may extend `PlanValidTo` and `PlanLeaseTicks` by one tick without changing `PlanId`, `PlanValidFrom`, support schedule, or anchors. A refresh on a replan tick extends the same `PlanId` without changing `PhaseEpoch` or releasing anchors. A change commits a new `PlanId` and releases anchors only for the limbs whose support/foothold changed. Both tick kinds are part of the decision record; replay restores the slots and the tick kind.

## Ledgers

Four ledgers stay separate:

| Ledger | Contents | Rule |
|---|---|---|
| `MotionLedger` | Prediction flags/age, anchor error, `PoseCorrection`/`PoseRootOffset`, contact/force correction, impulse debt `D`/`J_repay`, applied/proposed plan ids, contact holes, `AngularMomentumLedgerSummary` | Additive and replay-recorded; debt units are impulse; angular summary closes with zero contact torque |
| `EnergyLedger` | Positive actuator work, gravity/external work, `BrakeWork`, `FrictionDissipation`, `ContactImpactLoss`, `RegenStored`, `RegenWorkIn`, `RegenGrant`, lift work, impulse debt | Closure/monotonicity checked; only `BrakeWork` may regenerate; friction/impact never regenerate |
| `AngularMomentumLedger` | `YawImpulseIn`, `ReactionImpulse`, zero `ContactTorqueImpulse`, per-tick/cumulative `YawMomentum`, caps | Closure checked; reaction accounted, not contact torque |
| `DisplayRootLedger` | Per-tick and per-plant `DisplayRootResidual`, caps, cumulative residual, release reason | Display-only; never read by canonical state or contact |

The energy ledger and display-root ledger are specified in [Numeric model](../Reference/NumericModel.md) and [Claim boundary](ClaimBoundary.md). Neither is a second body writer.

## Replay bundle

A replay bundle is the tuple of everything a deterministic replay needs beyond the input stream:

- host probe and snapshot hashes, `SnapshotAge`, geometry hash, `FieldEpoch`, and `SkeletonId`;
- job schedule, LOD/mode, FP mode, and tick rate;
- applied/proposed plan ids, `TickKind`, validity/lease, draft/commit record or `LeaseExtended`, and anchor-release events;
- pose history, anchors, force-response state, prediction debt, contact holes, energy and angular ledgers, display-root residual/ledger, and corrections.

A bundle that omits the host evidence or the plan slot is incomplete and cannot claim replay identity. Kernel replay frames remain byte-comparable; the floating PCMF is replay-deterministic by decision record.

## Modes

| Mode | Body state | PCMF role |
|---|---|---|
| `Kernel` | Kernel | Pose only; no root offset |
| `Blended` | Kernel | Pose + bounded pose correction; no body write |
| `Decoupled` | Kernel | Pose only; diagnostics/debug |
| `Coupled` | Kernel | Removed. A bounded request needs an explicit consumer and a test; it is not a hidden displacement path. |

Mode switches use hysteresis; a switch tick writes one mode/epoch.

External gameplay impulses, explosions, montage, clamber, ragdoll, and vehicles use an `AuthorityToken` or an explicit handoff state machine:

| State | Entry | Exit |
|---|---|---|
| `KernelOwned` | Default | A valid token enters `FreezePending` |
| `FreezePending` | Token accepted | Snapshot state/anchors, then `ExternalOwned` |
| `ExternalOwned` | Freeze complete | External writes a bounded state/teleport correction and requests resume |
| `ResumePending` | Resume requested | Kernel validates correction, releases anchors, applies it, then `KernelOwned` |

The token carries holder, scope, priority, `StartTick`, `ExpiryTick`, and a state serial. An expired, conflicting, or out-of-scope token is rejected. The external side never writes canonical state directly; it writes a correction that the kernel validates and applies, so there is no silent displacement.

**Network reconciliation is out of scope for the motion contract.** This design does not specify a wire format, client prediction, or rollback, and makes no network claim. The plan/phase/field epochs are reserved as future join keys; they are not evidence of a network model.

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
| Network correction | Out of scope; no client-prediction or network-correction path |
| Stale report / committed plan change | Release only changed anchors; use last actual report; no stale pose correction |
| Plan refresh | Keep plan/phase/anchor; extend validity; no fallback |
| Contact transition without a committed plan | `UnpredictedTransition`; no predicted impulse; record hole rate/impulse/duration and debt |
| Plan-confirmed transition | Bounded normal pre-contact ramp; no propulsion; debt booked and corrected |
| Plan lease during LOD | Keep the applied plan and confirmed anchors; label `PlanLease`; no fresh-confirmation claim |
| Ballistic flight, jump, fall, landing impulse | Out of scope; height is a support plan; reference gravity path is debug only |
| Display residual cap exceeded | Clamp the residual, flag, and keep canonical state unchanged |
| Network/rollback | Out of scope; local replay/rollback only |

## Implementation

| File | Role |
|---|---|
| `Cbl/Coupling/Contract.h` | Quantized kernel layout and the motion-contract blocks (plan, phase, limbs, supports, frames, pose) |
| `Cbl/Coupling/Scheduler.h` | `CouplingScheduler`: the one-tick latch, serve, reconcile, mode hysteresis |
| `Cbl/Coupling/MotionScheduler.h` | `MotionScheduler`: plan slots, prediction, correction, leases, debt and contact-hole ledger |
| `Cbl/Coupling/Coupling.h` | `AnimGaitState`, latch, pose-offset ledger |
| `Cbl/Coupling/FootSlip.h` | Slip ratio diagnostic |
| `Demo/Reference/Bridge/MotionCoupling.*` | Query/report conversion and pose adjustment |

Tests cover contract layout/version/capacity/validation, pose buffer lifetime, freshness, applied/proposed plan validity, refresh versus change, plan lease, contact-state classification, hole metrics, impulse cap/debt, braking/regen ledger, display-root caps, bounded correction, absolute anchor error, mode hysteresis, external handoff, anchor release, fallback, and replay. See [Motion contract](Contract.md) and [Frame pipeline](FramePipeline.md).
