# Contract v2

`MotionQueryV2` / `MotionReportV2` are the typed boundary between the kernel and the PCMF. The contract defines the field, capacity, validation, determinism, and transport. It is a target contract; V1 remains a compatibility path.

## Scope

The contract is the only data path between layers. The kernel does not include the PCMF; the PCMF does not include kernel types. A backend implements:

```text
Evaluate(const MotionQueryV2& query, PoseBuffer& pose) -> MotionReportV2
```

`PoseBuffer` is caller-owned, fixed-capacity, and valid for the call. There is no pose handle with a lifetime across a library boundary.

## Query fields

| Block | Field | Type/unit | Frame | Capacity | Invalid |
|---|---|---|---|---|---|
| Identity | `Tick`, `StateEpoch`, `Mode`, `ModeEpoch`, `DeltaMicroseconds` | u64/u32/u16 | - | - | 0 tick = first |
| Body | `Position`, `Velocity` | 12.4 fixed m, 16.16 fixed m/s | kernel world | - | non-finite, extreme |
| Body | `Facing`, `YawRate`, `Height` | 15-bit fraction, 16.16 fixed rad/s, 12.4 fixed m | world | - | zero facing |
| Body | `Grounded`, `ContactCount` | flags/u8 | - | 8 | count > capacity |
| Trajectory | `Samples[H]` (position, velocity, facing, contact mask, available accel/traction, required impulse, flags) | fixed structs | world | H=8 | `Saturated`, `Unknown` |
| Limbs | `Phase`, `PhaseRate`, `Contact`, `NormalForce`, `TangentialForce`, `Impulse`, `LoadShare`, `Traction`, `Windup`, `Slip` | 16-bit fraction/…/15-bit fraction | body/support | L=8 | `LimbInvalid` |
| Supports | `SupportPlanes[P]` (point, normal, surface velocity, friction, load, traction, anchor age) | fixed structs | world | P=8 | count > P |
| Plan | `PlanId`, `PatternId`, `PhaseEpoch`, per-limb windows/footholds/confidence | fixed structs | world | L=8 | invalid plan rejects |
| Environment | `HeightWindow` samples, footprints, confidence | fixed arrays | world | W=64 | missing -> fallback |
| Aim/host | `AimYaw`, `TorsoYaw`, style, hints | 15-bit fraction; POD | body | - | hints ignored if invalid |

The query is solver-authored. `StateTick`/`StateEpoch` prove freshness; the host-hint block is non-physical and cannot carry authority.

## Report fields

| Block | Field | Type/unit | Capacity | Invalid |
|---|---|---|---|---|
| Pose | `Joints[J]` local transforms | 16.16 fixed TRS | J=128 | non-finite -> reject |
| Root | `RootDelta`, `RootDeltaYaw`, actual travel | 12.4 fixed m, 16.16 fixed rad | - | teleport flag |
| Phase | `PhaseEpoch`, `BodyPhase`, `LimbPhase[L]`, `PhaseConfidence[L]`, `PhaseFlags` | 16-bit fraction | L=8 | conflict -> fallback |
| Contact | `Anchors[L]` (world, age, plant id, release reason), absolute slip, per-plant peak | fixed | L=8 | invalid anchor releases |
| Plan | `PlanId`, `PlanFlags`, chosen footholds/confidence | fixed | L=8 | rejected plan |
| Force | applied response offsets, phase-rate response | 16.16 fixed | L=8 | clipped flag |
| Correction | `PoseCorrection`, `ContactCorrection`, prediction flags/age, quality | fixed | - | clipped |
| Pose lifetime | caller-owned buffer | J transforms | J=128 | capacity fail -> report |

A report that fails validation is rejected; the kernel keeps its last valid contact/state and reports a quality flag. A buggy backend cannot inject a predicted impulse without passing the plan/phase/anchor/confidence gate.

## Capacity and crowd

| Item | Target |
|---|---|
| Contacts per character | 8 limbs, up to 4 contact points per foot, fixed capacity |
| Snapshot | per character; 64 actors is a world default, not the PCMF target |
| 100 characters | 100 per-character snapshots; no single 512-contact world pool |
| Overflow | reject the plan/snapshot segment, never silently truncate support |
| Contact LOD | at least one support contact per character; distant detail may drop swing probes |
| Query/report | fixed capacity; size is part of the version |

The earlier `CollisionSnapshotT<64, 512>` is a host default. Crowd mode uses one snapshot per character or a partitioned pool, with explicit contact priority/eviction and a support-preserving LOD.

## Validation

Validate before use:

- schema/version/layout/size;
- finite floats and in-range quanta;
- `ContactCount <= capacity`, plan/limb counts, pose joint count;
- facing unit length, normal unit length, non-degenerate support;
- phase in `[0,1)`, epoch non-decreasing;
- anchor/slip/force ranges; plan reach/penetration/step;
- mode/epoch consistency; pose buffer capacity.

Failure: reject the report/plan, keep the last valid state, release anchors on a discontinuity, set quality flags. Do not "repair" a hostile or malformed report silently.

## Determinism

| Scope | Guarantee |
|---|---|
| Kernel fixed-point | Bitwise on supported platforms |
| Kernel floating | Same binary/platform |
| PCMF | Canonicalized decision record: top-k order, quantized weights/phase, fixed iteration order, LOD/mode/plan id |
| Full loop | Replay includes predicted report, contact plan, phase epoch, LOD, mode, prediction-debt ledger, corrections |

A floating PCMF does not inherit bitwise kernel determinism. The full-system claim is deterministic replay of the decision record, not cross-platform bitwise equality.

## Modes, external interaction, network

| Mode | Body state | PCMF | Allowed corrections |
|---|---|---|---|
| `Kernel` | Kernel | Pose only | Bounded pose offset |
| `Blended` | Kernel | Pose + bounded pose correction | No body write |
| `Decoupled` | Kernel | Pose only/diagnostics | None |
| `Coupled` | Removed, or bounded request with an explicit consumer | Not a hidden displacement path | Reject without consumer |

External interaction: gameplay impulses, explosions, montage, clamber, ragdoll, and vehicles use an **external impulse grant** or an explicit authority handoff. The handoff freezes the kernel, records the external authority, and resumes with a state/teleport correction. No silent bypass.

Network: authoritative server or host; clients predict with the same predictor and reconcile by state/plan epoch; rollback restores canonical state, phase epoch, plan id, anchors, prediction debt, and LOD/mode. If network authority is not implemented, the docs must not claim it; remove the network claim until the model exists.

## Morphology and scale

The contract is morphology-neutral (up to 8 limb channels). The field is not automatically neutral: a topology/retarget map defines limb roles, joint mapping, foot frame, reach, and scale. Gates (step, slip, skin, slope) use a per-morphology profile scaled by body dimensions, not fixed humanoid meters.

## Versioning and status

- `schema_version` in every block; unknown version is rejected.
- Additive fields bump the minor; layout/capacity changes bump the major.
- The V1 C ABI remains for kernel step/contact/arbitrate/snapshot/hash; the PCMF backend interface is C++ and not part of the stable C ABI unless a C wrapper is added.
- Status is defined once in [Status](Status.md).

## Related documents

- [Phase model](PhaseModel.md), [contact plan](ContactPlan.md).
- [Claim boundary](ClaimBoundary.md): physical vs accounted.
- [Coupling](Coupling.md): schedule/corrections.
- [Motion adaptation](MotionAdaptation.md): PCMF.
