# Motion contract

`MotionQuery` / `MotionReport` are the typed boundary between the kernel and the PCMF. The contract defines the field, capacity, validation, determinism, and transport. It is a target contract; the kernel layout remains a compatibility path.

## Scope

The contract is the only data path between layers. The kernel does not link the PCMF. The PCMF consumes the shared motion contract; the contract header currently includes the kernel scalar aliases for its base block, so the PCMF compiles against those aliases but does not include kernel behavior or call kernel state operations. A backend implements:

```text
bool Evaluate(const MotionQuery& query, MotionPoseBuffer& pose, MotionReport& report)
```

`MotionPoseBuffer` is caller-owned, fixed-capacity, and valid for the call. There is no pose handle with a lifetime across a library boundary.

The PCMF boundary is **C++-only**. `MotionQuery`/`MotionReport` are standard-layout fixed-capacity types with an explicit schema version and size; no exceptions, RTTI, allocation, or ownership cross the boundary. The stable C ABI subset remains the kernel step/contact/arbitrate/snapshot/hash surface. Cross-language hosts use that subset for the kernel and a C++ shim for the PCMF; the PCMF boundary is not a C ABI, and no C wrapper is provided by this contract.

## Model boundary

The contract is for an **upright, yaw-only, quasi-static** load model. It has no inertia tensor, no pitch/roll, no falling/recovery, no contact torque, and no ballistic vertical trajectory. `CoMOffset` is declared only for CoP/support geometry, not used as a dynamics state. `ContactCount` counts loaded sole points; `C_limb` counts loaded limbs. A contract that requests ballistic flight/jump/fall/landing impulse is out of scope.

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

This table is the only fixed-point statement. Position and root do not use a `12.4` layout. The 20.12 range covers scene-scale travel, and the 45 mm slip gate spans 184 quanta, so it is resolvable at the transport quantum.

Fixed-layout blocks spell every alignment gap as an explicit `Reserved` member. The query, report, plan, predicted report, and observability blocks are compared and hashed byte for byte; implicit padding would let indeterminate stack bytes make otherwise identical ticks disagree.

## Query fields

| Block | Field | Type/unit | Frame | Capacity | Invalid |
|---|---|---|---|---|---|
| Identity | `Tick`, `StateEpoch`, `Mode`, `ModeEpoch`, `DeltaMicroseconds`, `FieldEpoch`, `SkeletonId`, `SnapshotAge`, `HostProbeHash`, `SnapshotHash` | u64/u32/u16 | - | - | epoch/ID/hash mismatch |
| Body | `Position`, `Velocity` | 20.12 fixed m (1/4096 m), 16.16 fixed m/s | kernel world | - | non-finite, out of range |
| Body | `Facing`, `YawRate`, `Height` | 15-bit fraction, 16.16 fixed rad/s, 20.12 fixed m | world | - | zero facing, height out of range |
| Body | `Grounded`, `ContactCount` (loaded sole points), `C_limb` (loaded limbs) | flags/u8/u8 | - | 32 points, 8 limbs | count/capacity mismatch |
| Trajectory | `Samples[H]` (position, velocity, facing, contact mask, available accel/traction, required impulse, flags) | fixed structs | world | H=8 | `Saturated`, `Unknown` |
| Limbs | `Phase`, `PhaseRate`, `Contact`, `NormalForce`, `TangentialForce`, `Impulse`, `LoadShare`, `CoPValid`, `Traction`, `Windup`, `Slip` | 16-bit fraction/…/15-bit fraction | body/support | L=8 | `LimbInvalid` |
| Contact index | `ContactPointId[P_c]` -> `LimbId`, `SolePointIndex`, `FrameId`, `PlaneId`, loaded flag | u8/u16 | support | P_c=32 | id/frame/plane mismatch |
| Supports | `SupportPlanes[P_s]` per loaded limb (point, normal, surface velocity, friction, `N_limb`, `LoadShare`, `CoP`, traction, anchor age, contact-frame base) | fixed structs | world | P_s=8 | count > capacity; CoP outside polygon |
| Contact frames | `ContactFrame[P_c]`: `ContactPointId`, `LimbId`, `SolePointIndex`, `FrameId`, `PlaneId`, point, normal, gradient | point 20.12 fixed m; normal 15-bit; gradient 16.16 | support/world | P_c=32 (8 limbs x 4 sole points) | frame/plane/id mismatch, missing point |
| Authority | `BrakeAuthority` (impulse cap), `LinearAuthority`, `AngularAuthority`, `PowerBudget`, `FootVelocityMin/Max`, `FootVelocitySource`, `AuthorityTag` | 1/65536 kg m/s, 16.16 force/torque, 1/1024 W, 16.16 m/s, enum | body | - | negative or non-finite rejects; source unknown rejects |
| Plan | `TickKind`, `AppliedPlanId`, `ProposedPlanId`, `PlanValidFrom/To`, `PlanLeaseTicks`, `LeaseRemaining`, `MaxLeaseTicks`, `ContactRegimeId`, `DirectionId`, `TerrainId`, `PatternId`, `PhaseEpoch`, `SupportSchedule[H_plan]`, `ExpectedNormalImpulse[L][H_plan]`, `ExpectedLoadShare[L][H_plan]`, `PreContactImpulse[L]`, `FootholdCandidates[L][K]`, chosen footholds/frames/confidence/flags | plan values 16.16 fixed; pre-contact impulse 1/65536 kg m/s | world | L=8, K=4, H_plan=64, expected arrays 512 | invalid plan rejects; expected load non-positive for a stance tick rejects |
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
| Root | `RootDelta`, `RootDeltaYaw` (canonical only), `PoseRootOffset`, `PoseCorrection`, visible-root composition, actual travel | 20.12 fixed m, 16.16 fixed rad | - | cap/teleport flag |
| Display root | `DisplayRootResidual[3]`, `DisplayRootResidualYaw`, `DisplayRootLedger`, per-plant ledger, caps, flags | 20.12 fixed m, 16.16 rad | - | cap exceed -> clamp/flag |
| Snapshot | `SnapshotAge`, `HostProbeHash`, `SnapshotHash` | u8 ticks / u64 | - | hash mismatch -> fallback |
| Phase | `PhaseEpoch`, `BodyPhase`, `LimbPhase[L]`, `PhaseConfidence[L]`, `PhaseFlags` | 16-bit fraction | L=8 | conflict -> fallback |
| Predicted report | per-limb contact state, anchor/foothold, support plane/frame id, phase/confidence, applied plan id/epoch, validity mask, reason bits | fixed | L=8 | whitelist violation rejects |
| Contact | `ContactState[L]`, `Anchors[L]` (world, age, plant id, release reason enum), contact frame ids, absolute slip, `PerPlantPeakAll`, `PerPlantPeakPostGrace`, `SlipDerate`, `GraceTicksElapsed`, `SlipControlMode`, roll-carry, hole records; `AppliedNormalForce`, `AppliedTangentialForce`, `AppliedImpulse` (propulsion), `AppliedNormalImpulse`, `AppliedContactPoint` | fixed | L=8, P_c=32 | invalid anchor releases |
| Plan | `PlanId`, `PlanState`, `TickKind`, `PlanValidFrom/To`, `PlanLeaseTicks`, `LeaseRemaining`, `MaxLeaseTicks`, `CommitTick`, `PlanFlags`, chosen footholds/confidence, `PlanDraft` schedule | fixed | L=8, K=4, H_plan=64 | rejected plan |
| Station | `FootVelocitySource`, `AuthorityTag`, authored fraction, clipped interval | 16.16 m/s, 15-bit fraction, enum | L=8 | source/clip mismatch rejects |
| Force | applied response offsets, phase-rate response, `PreContactImpulseApplied` | 16.16 fixed / 1/65536 kg m/s | L=8 | clipped flag |
| Correction | `PoseCorrection` (including pose root offset), `ContactCorrection`, `PredictedReport` validity, prediction flags/age, impulse debt `D`, `J_repay`, energy ledger summary (`BrakeWork`, `FrictionDissipation`, `ContactImpactLoss`, `RegenStored`, `RegenWorkIn`, `RegenGrant`), `AngularMomentumLedgerSummary`, contact holes, quality | fixed | angular summary 1; energy summary 1 | clipped; visible cap exceeded |
| Pose lifetime | caller-owned buffer | J transforms | J=128 | capacity fail -> report |

A report that fails validation is rejected; the kernel keeps its last valid contact/state and reports a quality flag. A buggy backend cannot inject a predicted impulse without passing the plan/phase/anchor/confidence gate. The report may carry a `PlanDraft`, but only the coupling layer can validate it against the corrected report and commit it at the tick boundary; the PCMF never commits.

`DisplayRootResidual` is display-only. It is not added to `RootDelta`, query position, support, contact, or anchors; the kernel never reads it. The ledger records the per-tick and per-plant accumulation, and replay restores it.

### PredictedReport is a strict subset

`PredictedReport` is the only predicted block. It contains per-limb contact state, anchor or planned foothold, support plane/contact-frame id, phase/confidence, applied plan id/epoch, validity mask, and reason bits. It does **not** contain pose, travel, slip, force, display residual, hole records, energy, or angular ledgers. A predictor that fills any of those channels violates the contract.

A plan-confirmed pre-contact ramp is a `PreContactImpulse` request consumed by the kernel under its positive budget and brake authority; it is not a `PredictedReport` force and not an applied force until the kernel accepts it. `ExpectedNormalImpulse[L][H_plan]` and `ExpectedLoadShare[L][H_plan]` are committed with the plan from gravity/duty/load share, so the hole impulse is `|ExpectedNormalImpulse - AppliedNormalImpulse|`; a plan that cannot supply them is invalid.

### Visible pose composition

The visible root is

```text
visible_root = canonical_body_proxy + PoseCorrection + DisplayRootResidual
```

`RootDelta`/`RootDeltaYaw` are canonical only. The report carries `PoseRootOffset` (the root part of `PoseCorrection`) separately from the joint pose correction. `PoseCorrection` is one bounded offset with a per-tick and per-plant cap and one ledger; it is not an independent solver root variable `delta_r`. The total visible offset is capped; replay records canonical, `PoseCorrection`, `PoseRootOffset`, and `DisplayRootResidual`. No component writes back to canonical state.

### Anchor release records

An anchor release is an explicit report event with limb, tick, old/new anchor, reason, and solver residual. The reason enum is `ContactLost`, `PlanChanged`, `ReachLimit`, `SupportPolytope`, `SlipLimit`, `PhaseConflict`, `RollReseat`, `SolveFailed`, `Teleport`, and `PlanExpired`. A committed plan change is the only plan event that releases an anchor; expiry is a failure. A roll reseat carries the accumulated slip; it is not a zeroing reset.

### Energy summary and debt

The report carries one energy summary:

| Field | Meaning |
|---|---|
| `BrakeWork` | Actuator brake work, `<= 0`; only source that may regenerate |
| `FrictionDissipation` | Friction/slide loss, `>= 0`; never regenerated |
| `ContactImpactLoss` | Contact-impact loss, `>= 0`; never regenerated |
| `RegenStored` | Retained `BrakeWork` under `E_regen_cap` |
| `RegenWorkIn` | Granted regen release, `E_out <= eta * RegenStored` |
| `RegenGrant` | `{E_out, eta}`; separate source, not `ActuatorWorkIn` or `B_pos` |
| `Dissipated` | Brake loss not regenerated plus friction/impact |
| `D`, `J_repay` | Impulse debt (`kg*m/s`) and per-tick repayment |

Debt uses impulse units; `D_max`, `T_repay`, and dimensionless `r_max` are profile fields. A `B_pos=0, D!=0` case clips/carries the debt and flags `DebtUnrepaid`.

### Angular ledger summary

The report carries one `AngularMomentumLedgerSummary` so a validator can audit closure without reading kernel internals:

| Field | Type/unit |
|---|---|
| `YawImpulseIn` | 16.16 fixed, 1/65536 kg*m^2/s |
| `ReactionImpulse` | 16.16 fixed, 1/65536 kg*m^2/s |
| `ContactTorqueImpulse` | 16.16 fixed; must be 0 in the motion contract |
| `YawMomentum` | per-tick and cumulative, 1/65536 kg*m^2/s |
| `YawCap` | 16.16 fixed |
| `Flags` | `YawCapClipped`, `ReactionAccounted`, `ContactTorqueNonZero` |

The closure `delta_YawMomentum = YawImpulseIn + ReactionImpulse + ContactTorqueImpulse` is checked within one quantum. A non-zero `ContactTorqueImpulse` rejects the report; `ReactionImpulse` is an accounted source/sink, not a contact torque.

## MorphologyProfile

The profile is versioned data; every gate and default reads it, not code branches. Mass and CoM offset are still declared for CoP geometry even though the dynamics do not use a CoM inertia.

| Field | Unit/default |
|---|---|
| `Mass`, `ComHeight` | kg, m |
| `CoMOffset` | body-frame 20.12 m; CoP geometry only |
| `JointLimits`, `Reach`, `Footprint` | per joint/limb; 20.12 m |
| `SolePointsPerLimb` | 4, fixed |
| `StepHeight`, `MaxSlopeCos` | m, cosine |
| `SlipLimit`, `GraceTicks`, `SlipDerateShape` | m, ticks, `{s0,s1}` |
| `DisplayTickCap`, `DisplayPlantCap` | 20.12 m |
| `E_regen_cap`, `RegenEta` | J per tick/plant, `[0,1]` |
| `D_max`, `T_repay`, `r_max` | kg*m/s, ticks, dimensionless |
| `c_min` | `[0,1]` |
| `PreContactTicks` | ticks |
| `MaxPoseCorrectionMeters`, `MaxVisibleRootMeters` | 20.12 m |
| `MaxSurfaceSpeed`, `MinSupportArea` | m/s, m^2 |
| `JointForceLimits`, `ProfileVersion` | per joint, u32 |

Validation rejects missing fields, non-finite values, non-positive mass/footprint/reach, sole points not 4, and caps outside their declared ranges. Defaults are profile data, not universal constants.

## Authoring schemas

The field asset carries these versioned blocks; the LDF container carries the arrays.

| Block | Content | Capacity |
|---|---|---|
| `patterns.compatibility` | allowed `(ContactRegimeId, DirectionId, TerrainId)` tuples and fallback order | 256 tuples |
| `RetargetMap` | source/target `SkeletonId`, limb-role map, joint map, foot frame, reach/scale | 8 limbs, 128 joints |
| `Style` | style anchors, stride, clearance, pelvis, arm/torso offsets, blend weights | 32 anchors |
| `CoverageBlock` | query cells, expected-use weights, error, validity, nearest pattern | 4096 cells |
| `LDF.Gait[]` | phase offsets, duty, stride, support polygon, pattern id | 64 entries |
| `LDF.Style[]` | style id and parameters | 64 entries |
| `LDF.ForceSite[]` | limb, force, direction, windup, follow-through, brake, slip limit | 128 entries |

Each block has an offset/count/stride, schema version, and checksum contribution. Unknown versions/flags are rejected, not guessed. The field validator checks capacity, references (`PlaneId`, `FrameId`, `SkeletonId`), and compatibility tuples before use.

## Capacity and crowd

| Item | Target |
|---|---|
| Limbs per character | L=8 |
| Sole points per foot | 4, fixed |
| Contact frames | P_c=32 (8 x 4); separate from P_s=8 support planes |
| Support schedule | H_plan=64 ticks; plan lease at least the horizon |
| Foothold candidates | K=4 per limb, 32 total |
| Contact points | `ContactPointId ∈ [0,32)`, each with `LimbId`/`SolePointIndex`; `ContactCount` is loaded points |
| Loaded limbs | `C_limb <= 8`; only these enter the QP |
| Active set | loaded limbs sorted by `ContactPointId` then `LimbId`; unloaded points excluded |
| Support planes vs frames | 8 per-limb planes (`PlaneId`) and 32 per-point frames (`FrameId`); a frame references exactly one plane |
| Snapshot | per character; 64 actors is a world default, not the PCMF target |
| Character count | 100 per-character snapshots is a planning reference, not a gate; no single 512-contact world pool |
| Overflow | reject the plan/snapshot segment, never silently truncate support |
| Contact LOD | at least one support contact per character; distant detail may drop swing probes |
| Query/report | fixed capacity; size is part of the version |

The capacity supports 8 limbs x 4 sole points without reusing the 8 per-limb support planes: each point frame references a `PlaneId`, and `ContactPointId` is the single transport index. A plan, report, or support schedule that exceeds its fixed capacity is rejected as a whole. The transport round-trip test must cover the 8 x 4 capacity, including position/root quanta, so a value cannot overflow the 20-bit fixed-point field on the way out or back.

The earlier `CollisionSnapshotT<64, 512>` is a host default. Crowd mode uses one snapshot per character or a partitioned pool, with explicit contact priority/eviction and a support-preserving LOD.

## Validation

Validate before use:

- schema/version/layout/size and fixed-capacity bounds;
- finite floats and in-range quanta, including 20.12 position/root;
- `ContactCount <= 32`, `C_limb <= ContactCount <= 8`, `L <= 8`, `P_c <= 32`, `P_s <= 8`, `K <= 4`, `H_plan <= 64`, pose joint count;
- facing unit length, normal unit length, non-degenerate support; every `ContactPointId` has a `LimbId`, `SolePointIndex < 4`, a `FrameId` and a `PlaneId` in range; unloaded points are not in the QP active set;
- `SnapshotAge` in `[0, MaxSnapshotAge]`; a zero-age contact claim requires `SnapshotAge == 0` and a matching host probe/snapshot hash;
- phase in `[0,1)`, epoch non-decreasing, `FieldEpoch` and `SkeletonId` matching the field asset; `PreContactImpulse` and `ExpectedNormalImpulse`/`ExpectedLoadShare` present for every planned stance tick;
- anchor/slip/force ranges; plan reach/penetration/step; support schedule covers every planned stance tick;
- support evidence: footprint area/reach, surface velocity within `MaxSurfaceSpeed`, per-limb `N_l >= 0`, `LoadShare` non-negative and summing to 1, CoP inside the support polygon with `dist/r_in <= CoPResidualTol`, and host probe/snapshot hash matching; single support is accepted;
- plan slot: `TickKind` is `Replan` or `Lease`; on `Replan`, `PlanState` is `Draft` before commit and `Committed` after; on `Lease`, `ProposedPlanId = 0` and `PlanValidTo`/`PlanLeaseTicks` extend together under `LeaseExtended`, capped by `MaxLeaseTicks = H_plan = 64`. The applied plan satisfies `PlanValidFrom <= N < PlanValidTo`; `PlanValidTo - PlanValidFrom <= PlanLeaseTicks <= MaxLeaseTicks`; `LeaseRemaining = PlanValidTo - N`; and `AppliedPlanId`/`ProposedPlanId` refer to known plans or zero. A lease test covers expiry at `PlanValidTo`, `LeaseExtended` incrementing both fields, and rejection beyond `MaxLeaseTicks`;
- `PredictedReport` carries only its whitelist; any pose/travel/slip/force/display/energy/angular field rejects the prediction;
- visible root composition uses `PoseCorrection` (including `PoseRootOffset`) plus `DisplayRootResidual`; total per-tick/per-plant caps hold; canonical is never written back;
- energy summary splits `BrakeWork`, `FrictionDissipation`, and `ContactImpactLoss`; `RegenWorkIn <= eta * RegenStored`; `D` is an impulse with `D_max`/`T_repay`/`r_max`; angular summary closes with `ContactTorqueImpulse = 0`;
- ballistic flight/jump/fall/landing flags are absent from the target path; a host that requests them is out of contract;
- `MorphologyProfile` fields/version present and valid (mass, footprint/reach, 4 sole points, slip/display/regen/debt caps, `c_min`, `PreContactTicks`);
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

Network reconciliation is out of scope for the motion contract. The contract does not define a wire format, client prediction, or rollback, and makes no network claim; the epochs are reserved as future join keys. External interaction uses the authority-token/freeze-resume state machine in [Coupling](Coupling.md), with a state/teleport correction applied by the kernel.

## Morphology and scale

The contract is morphology-neutral (up to 8 limb channels). The field is not automatically neutral: a topology/retarget map defines limb roles, joint mapping, foot frame, reach, and scale. Gates (step, slip, skin, slope) use a per-morphology profile scaled by body dimensions, not fixed humanoid meters.

## Versioning and status

- `schema_version` in every block; unknown version is rejected.
- Additive fields bump the minor; layout/capacity changes bump the major.
- The C ABI remains for kernel step/contact/arbitrate/snapshot/hash; it is the stable C ABI subset. The PCMF boundary is C++-only and is not part of that subset. No C wrapper is promised; a host that needs C access uses the kernel C ABI plus a C++ shim for the PCMF.
- Capacity changes are major-version changes; additive fields bump the minor.
- Status is defined in [Status](Status.md).

## Related documents

- [Phase model](PhaseModel.md), [contact plan](ContactPlan.md).
- [Claim boundary](ClaimBoundary.md): physical vs accounted.
- [Coupling](Coupling.md): schedule/corrections.
- [Motion adaptation](MotionAdaptation.md): PCMF.


## Implementation

The fixed-capacity motion blocks are implemented in
`Cbl/Coupling/MotionData.h`; `MotionQuery` and `MotionReport` extend them in
`Cbl/Coupling/Contract.h`. The pose buffer is `MotionPoseBuffer`, the plan type is
`ContactPlan`, and the predicted report is `PredictedReport`. The coupling-side
plan slot, prediction, correction, lease, and debt behavior is implemented by
`Cbl/Coupling/MotionScheduler.h/.cpp`.

The binary field asset, coverage optimizer, hot-reload epoch swap, and the full
validation matrix remain specified work. The PCMF prototype uses a procedural
humanoid field; see [PCMF layer](../Implementation/PcmfLayer.md).
