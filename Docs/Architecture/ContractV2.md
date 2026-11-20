# Contract v2

`MotionQueryV2` / `MotionReportV2` are the typed boundary between the kernel and the PCMF. The contract defines the field, capacity, validation, determinism, and transport. It is a target contract; V1 remains a compatibility path.

## Scope

The contract is the only data path between layers. The kernel does not include the PCMF; the PCMF does not include kernel types. A backend implements:

```text
Evaluate(const MotionQueryV2& query, PoseBuffer& pose) -> MotionReportV2
```

`PoseBuffer` is caller-owned, fixed-capacity, and valid for the call. There is no pose handle with a lifetime across a library boundary.

The v2 PCMF boundary is **C++-only**. `MotionQueryV2`/`MotionReportV2` are standard-layout fixed-capacity types with an explicit schema version and size; no exceptions, RTTI, allocation, or ownership cross the boundary. The stable C ABI subset remains the kernel step/contact/arbitrate/snapshot/hash surface. Cross-language hosts use that subset for the kernel and a C++ shim for the PCMF; v2 is not a C ABI, and no C wrapper is provided by this contract.

## Fixed point and transport

| Quantity | Representation | Quantum / range |
|---|---|---|
| Position, root, height, display residual | signed 20-bit, 12 fractional bits (20.12) | 1/4096 m; `[-128, 128)` m |
| Speed, surface velocity | 16.16 fixed | 1/65536 m/s |
| Angle, yaw rate, angular velocity | 16.16 fixed | 1/65536 rad or rad/s |
| Direction, facing axis | 15-bit fraction | per axis |
| Load share, ratio, confidence | 15-bit fraction | `[0, 1]` |
| Normal force | 1/1024 N | contract/replay view |
| Brake authority (impulse cap) | 1/65536 kg*m/s | `J_brake_max` |
| Angular impulse, yaw momentum | 1/65536 kg*m^2/s | 16.16 fixed |
| Power budget | 1/1024 W | `B_pos = P_act dt` |
| Plan and phase time | integer ticks, `u32` | 1 tick |

This table is the only v2 fixed-point statement. Position and root do not use a `12.4` layout. The 20.12 range covers scene-scale travel, and the 45 mm slip gate spans 184 quanta, so it is resolvable at the transport quantum.

## Query fields

| Block | Field | Type/unit | Frame | Capacity | Invalid |
|---|---|---|---|---|---|
| Identity | `Tick`, `StateEpoch`, `Mode`, `ModeEpoch`, `DeltaMicroseconds`, `FieldEpoch`, `SkeletonId`, `SnapshotAge`, `HostProbeHash`, `SnapshotHash` | u64/u32/u16 | - | - | epoch/ID/hash mismatch |
| Body | `Position`, `Velocity` | 20.12 fixed m (1/4096 m), 16.16 fixed m/s | kernel world | - | non-finite, out of range |
| Body | `Facing`, `YawRate`, `Height` | 15-bit fraction, 16.16 fixed rad/s, 20.12 fixed m | world | - | zero facing, height out of range |
| Body | `Grounded`, `ContactCount` | flags/u8 | - | 32 | count > capacity |
| Trajectory | `Samples[H]` (position, velocity, facing, contact mask, available accel/traction, required impulse, flags) | fixed structs | world | H=8 | `Saturated`, `Unknown` |
| Limbs | `Phase`, `PhaseRate`, `Contact`, `NormalForce`, `TangentialForce`, `Impulse`, `LoadShare`, `Traction`, `Windup`, `Slip` | 16-bit fraction/…/15-bit fraction | body/support | L=8 | `LimbInvalid` |
| Supports | `SupportPlanes[P_s]` (point, normal, surface velocity, friction, load, traction, anchor age, first contact-frame index) | fixed structs | world | P_s=8 | count > capacity |
| Contact frames | `ContactFrame[P_c]`: `FrameId`, `PlaneId`, `SolePointIndex`, point, normal, gradient | point 20.12 fixed m; normal 15-bit; gradient 16.16 | support/world | P_c=32 (8 limbs x 4 sole points) | frame/plane mismatch, missing point |
| Authority | `BrakeAuthority` (impulse cap), `LinearAuthority`, `AngularAuthority`, `PowerBudget` | 1/65536 kg m/s, 16.16 force/torque, 1/1024 W | body | - | negative or non-finite rejects |
| Plan | `TickKind`, `AppliedPlanId`, `ProposedPlanId`, `PlanValidFrom/To`, `PlanLeaseTicks`, `LeaseRemaining`, `MaxLeaseTicks`, `ContactRegimeId`, `DirectionId`, `TerrainId`, `PatternId`, `PhaseEpoch`, `SupportSchedule[H_plan]`, `FootholdCandidates[L][K]`, chosen footholds/frames/confidence/flags | fixed structs | world | L=8, K=4, H_plan=64 | invalid plan rejects |
| Environment | `HeightWindow` samples, footprints, confidence | fixed arrays | world | W=64 | missing -> fallback |
| Aim/host | `AimYaw`, `TorsoYaw`, style, hints | 15-bit fraction; POD | body | - | hints ignored if invalid |

The query is solver-authored. `StateTick`/`StateEpoch` prove freshness; `FieldEpoch` and `SkeletonId` prove field/topology identity; the host-hint block is non-physical and cannot carry authority.

### Plan blocks

`PlanDraft` and `CommittedPlan` share one fixed layout; `PlanState` distinguishes them:

| Field | Meaning |
|---|---|
| `PlanId` | Monotonic id assigned at draft creation; retained on commit |
| `TickKind` | `Replan` or `Lease`; a lease tick has no draft and no commit |
| `ContactRegimeId`, `DirectionId`, `TerrainId` | The three pattern axes; `PatternId` is their packed tuple |
| `PlanState` | `Draft`, `Committed`, `NoPlan`, or `Rejected`; only `Committed` is executable |
| `PlanValidFrom/To` | Tick interval `[from, to)` in which the committed plan may be applied; `LeaseRemaining = to - N` |
| `PlanLeaseTicks` | Total lease duration from `PlanValidFrom`; at least the horizon and at most `MaxLeaseTicks`; `LeaseExtended` increments it with `PlanValidTo` |
| `MaxLeaseTicks` | Global lease cap, `H_plan = 64` ticks; not the tier replan interval |

| `CommitTick` | Tick that promoted the draft; zero for a draft |
| `SupportSchedule[H_plan]` | Per tick: support mask and double-support/flight state |
| `FootholdCandidates[L][K]` | Per limb: candidate point, normal, score, frame id, validity |
| `LimbPlan[L]` | Plant/release ticks, chosen foothold/frame ids, confidence, swing clearance |

`AppliedPlanId` is the committed plan in force. On a `ReplanTick`, `ProposedPlanId` is the draft produced for the next tick and becomes applied only after a coupling commit. On a `LeaseTick`, `ProposedPlanId` is 0, no draft exists, and the coupling carries or extends the committed lease under `LeaseExtended`. The query carries the applied plan and the last proposed id; the report carries the new draft and its commit status on a replan, or the lease extension on a lease. A draft never enters the kernel step.

`ContactFrame` is per sole point and does not reuse the `SupportPlanes` array. Each frame references its support plane by `PlaneId`. The gradient is the two-component support-patch slope in the plane frame; the normal is unit length.

## Report fields

| Block | Field | Type/unit | Capacity | Invalid |
|---|---|---|---|---|
| Pose | `Joints[J]` local transforms | 16.16 fixed TRS | J=128 | non-finite -> reject |
| Root | `RootDelta`, `RootDeltaYaw`, actual travel | 20.12 fixed m, 16.16 fixed rad | - | teleport flag |
| Display root | `DisplayRootResidual[3]`, `DisplayRootResidualYaw`, `DisplayRootLedger`, per-plant ledger, caps, flags | 20.12 fixed m, 16.16 rad | - | cap exceed -> clamp/flag |
| Snapshot | `SnapshotAge`, `HostProbeHash`, `SnapshotHash` | u8 ticks / u64 | - | hash mismatch -> fallback |
| Phase | `PhaseEpoch`, `BodyPhase`, `LimbPhase[L]`, `PhaseConfidence[L]`, `PhaseFlags` | 16-bit fraction | L=8 | conflict -> fallback |
| Contact | `ContactState[L]`, `Anchors[L]` (world, age, plant id, release reason enum), contact frame ids, absolute slip, per-plant peak, `SlipDerate`, `GraceTicksElapsed`, `SlipControlMode`, roll-carry, hole records | fixed | L=8, P_c=32 | invalid anchor releases |
| Plan | `PlanId`, `PlanState`, `TickKind`, `PlanValidFrom/To`, `PlanLeaseTicks`, `LeaseRemaining`, `MaxLeaseTicks`, `CommitTick`, `PlanFlags`, chosen footholds/confidence, `PlanDraft` schedule | fixed | L=8, K=4, H_plan=64 | rejected plan |
| Force | applied response offsets, phase-rate response | 16.16 fixed | L=8 | clipped flag |
| Correction | `PoseCorrection`, `ContactCorrection`, prediction flags/age, prediction debt (impulse/energy), energy ledger summary, `AngularMomentumLedgerSummary`, contact holes, quality | fixed | `AngularMomentumLedgerSummary`: 1 record | clipped |
| Pose lifetime | caller-owned buffer | J transforms | J=128 | capacity fail -> report |

A report that fails validation is rejected; the kernel keeps its last valid contact/state and reports a quality flag. A buggy backend cannot inject a predicted impulse without passing the plan/phase/anchor/confidence gate. The report may carry a `PlanDraft`, but only the coupling layer can validate it against the corrected report and commit it at the tick boundary; the PCMF never commits.

`DisplayRootResidual` is display-only. It is not added to `RootDelta`, query position, support, contact, or anchors; the kernel never reads it. The ledger records the per-tick and per-plant accumulation, and replay restores it.

### Anchor release records

An anchor release is an explicit report event with limb, tick, old/new anchor, reason, and solver residual. The reason enum is `ContactLost`, `PlanChanged`, `ReachLimit`, `SupportPolytope`, `SlipLimit`, `PhaseConflict`, `RollReseat`, `SolveFailed`, `Teleport`, and `PlanExpired`. A committed plan change is the only plan event that releases an anchor; expiry is a failure. A roll reseat carries the accumulated slip; it is not a zeroing reset.

### Angular ledger summary

The report carries one `AngularMomentumLedgerSummary` so a validator can audit closure without reading kernel internals:

| Field | Type/unit |
|---|---|
| `YawImpulseIn` | 16.16 fixed, 1/65536 kg*m^2/s |
| `ReactionImpulse` | 16.16 fixed, 1/65536 kg*m^2/s |
| `ContactTorqueImpulse` | 16.16 fixed; must be 0 in v2 |
| `YawMomentum` | per-tick and cumulative, 1/65536 kg*m^2/s |
| `YawCap` | 16.16 fixed |
| `Flags` | `YawCapClipped`, `ReactionAccounted`, `ContactTorqueNonZero` |

The closure `delta_YawMomentum = YawImpulseIn + ReactionImpulse + ContactTorqueImpulse` is checked within one quantum. A non-zero `ContactTorqueImpulse` rejects the report; `ReactionImpulse` is an accounted source/sink, not a contact torque.

## Capacity and crowd

| Item | Target |
|---|---|
| Limbs per character | L=8 |
| Sole points per foot | 4, fixed |
| Contact frames | P_c=32 (8 x 4); separate from P_s=8 support planes |
| Support schedule | H_plan=64 ticks; plan lease at least the horizon |
| Foothold candidates | K=4 per limb, 32 total |
| Contact count | up to 32 per character |
| Snapshot | per character; 64 actors is a world default, not the PCMF target |
| 100 characters | 100 per-character snapshots; no single 512-contact world pool |
| Overflow | reject the plan/snapshot segment, never silently truncate support |
| Contact LOD | at least one support contact per character; distant detail may drop swing probes |
| Query/report | fixed capacity; size is part of the version |

The capacity supports the worst case of 8 limbs with 4 sole points each without colliding with the 8 support planes: per-point frames reference planes by `PlaneId`. A plan, report, or support schedule that exceeds its fixed capacity is rejected as a whole. The transport round-trip test must cover the 8 x 4 capacity, including position/root quanta, so a value cannot overflow the 20-bit fixed-point field on the way out or back.

The earlier `CollisionSnapshotT<64, 512>` is a host default. Crowd mode uses one snapshot per character or a partitioned pool, with explicit contact priority/eviction and a support-preserving LOD.

## Validation

Validate before use:

- schema/version/layout/size and fixed-capacity bounds;
- finite floats and in-range quanta, including 20.12 position/root;
- `ContactCount <= 32`, `L <= 8`, `P_c <= 32`, `P_s <= 8`, `K <= 4`, `H_plan <= 64`, pose joint count;
- facing unit length, normal unit length, non-degenerate support, contact-frame `PlaneId` in range and `SolePointIndex < 4`;
- `SnapshotAge` in `[0, MaxSnapshotAge]`; a zero-age contact claim requires `SnapshotAge == 0` and a matching host probe/snapshot hash;
- phase in `[0,1)`, epoch non-decreasing, `FieldEpoch` and `SkeletonId` matching the field asset;
- anchor/slip/force ranges; plan reach/penetration/step; support schedule covers every planned stance tick;
- support evidence: footprint area/reach, surface velocity within `MaxSurfaceSpeed`, load shares non-negative and summing to 1, CoP inside the support polytope, and host probe/snapshot hash matching;
- plan slot: `TickKind` is `Replan` or `Lease`; on `Replan`, `PlanState` is `Draft` before commit and `Committed` after; on `Lease`, `ProposedPlanId = 0` and `PlanValidTo`/`PlanLeaseTicks` extend together under `LeaseExtended`, capped by `MaxLeaseTicks = H_plan = 64`. The applied plan satisfies `PlanValidFrom <= N < PlanValidTo`; `PlanValidTo - PlanValidFrom <= PlanLeaseTicks <= MaxLeaseTicks`; `LeaseRemaining = PlanValidTo - N`; and `AppliedPlanId`/`ProposedPlanId` refer to known plans or zero. A lease test covers expiry at `PlanValidTo`, `LeaseExtended` incrementing both fields, and rejection beyond `MaxLeaseTicks`;
- display residual within per-tick and per-plant caps; energy and angular ledger summaries close within one quantum, with `ContactTorqueImpulse = 0`;
- mode/epoch consistency; pose buffer capacity.

Failure: reject the report/plan, keep the last valid state, release anchors on a discontinuity, set quality flags. A rejected draft never replaces a valid committed plan; a rejected report cannot advance the plan slot. Do not "repair" a hostile or malformed report silently.

## Determinism

| Scope | Guarantee |
|---|---|
| Kernel fixed-point | Bitwise on supported platforms |
| Kernel floating | Same binary/platform |
| PCMF | Canonicalized decision record: top-k order, quantized weights/phase, fixed iteration order, LOD/mode/plan id |
| Full loop | Replay includes predicted report, applied/proposed plan ids and validity, tick kind, draft/commit or lease-extension record, phase/field/skeleton epoch, host probe/snapshot hash, snapshot age, job schedule/LOD, FP mode, prediction-debt ledger, contact holes, energy and angular ledgers, display-root residual, corrections |

A floating PCMF does not inherit bitwise kernel determinism. The full-system claim is deterministic replay of the decision record, not cross-platform bitwise equality. Both plan slots and the display-root ledger are part of that record.

## Modes, external interaction, network

| Mode | Body state | PCMF | Allowed corrections |
|---|---|---|---|
| `Kernel` | Kernel | Pose only | Bounded pose offset |
| `Blended` | Kernel | Pose + bounded pose correction | No body write |
| `Decoupled` | Kernel | Pose only/diagnostics | None |
| `Coupled` | Removed, or bounded request with an explicit consumer | Not a hidden displacement path | Reject without consumer |

External interaction: gameplay impulses, explosions, montage, clamber, ragdoll, and vehicles use an **external impulse grant** or an explicit authority handoff. The handoff freezes the kernel, records the external authority, and resumes with a state/teleport correction. No silent bypass.

Network reconciliation is out of scope for v2. The contract does not define a wire format, client prediction, or rollback, and makes no network claim; the epochs are reserved as future join keys. External interaction uses the authority-token/freeze-resume state machine in [Coupling](Coupling.md), with a state/teleport correction applied by the kernel.

## Morphology and scale

The contract is morphology-neutral (up to 8 limb channels). The field is not automatically neutral: a topology/retarget map defines limb roles, joint mapping, foot frame, reach, and scale. Gates (step, slip, skin, slope) use a per-morphology profile scaled by body dimensions, not fixed humanoid meters.

## Versioning and status

- `schema_version` in every block; unknown version is rejected.
- Additive fields bump the minor; layout/capacity changes bump the major.
- The V1 C ABI remains for kernel step/contact/arbitrate/snapshot/hash; it is the stable C ABI subset. The v2 PCMF boundary is C++-only and is not part of that subset. No C wrapper is promised; a host that needs C access uses the kernel C ABI plus a C++ shim for the PCMF.
- Capacity changes are major-version changes; additive fields bump the minor.
- Status is defined once in [Status](Status.md).

## Related documents

- [Phase model](PhaseModel.md), [contact plan](ContactPlan.md).
- [Claim boundary](ClaimBoundary.md): physical vs accounted.
- [Coupling](Coupling.md): schedule/corrections.
- [Motion adaptation](MotionAdaptation.md): PCMF.
