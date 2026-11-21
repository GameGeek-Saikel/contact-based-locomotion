# Field asset

The PCMF field is a compact, versioned asset. This page defines its binary format, build pipeline, contact-pattern separation, coverage metric, and hot-reload rules. It defines the authoring and data plane.

## Separation of pose and contact

The field does **not** blend contact bits. It stores:

1. **Pose field:** phase-parameterized pose primitives, coefficients, basis, style anchors.
2. **Contact patterns:** a small discrete set of per-limb windows/offsets/order/duty plus a compatibility table (`patterns.compatibility`) over regime, direction/aim, and terrain. Each pattern has an id; the PCMF selects one compatible tuple (hysteresis), then blends poses inside it. The table is authoring data validated by the field validator.
3. **Control anchors:** `z_i`, metric `W`, temperature `tau`, top-k.
4. **Coverage metadata:** query-space cells, counts, nearest anchors, validity/fallback flags.
5. **Topology/retarget:** `SkeletonId`, limb-role mask, skeleton joint map, foot/sole frame definitions, contact-frame plane ids, reach/scale profile.

`SkeletonId` is a stable content id for the skeleton and topology the field targets. `FieldEpoch` is a runtime monotonic epoch assigned when a field is loaded and incremented on an atomic swap; it is carried in the contract and replay but is not baked into the asset. A field or plan whose `SkeletonId` does not match the character is rejected; a stale `FieldEpoch` invalidates cached decisions and forces re-evaluation.

A pattern change is a contact event with a bounded transition, not a fractional support blend. A pose blend weight never multiplies a support bit into a fractional value used by the force gate.

## Binary format

Little-endian, aligned, fixed header:

| Offset | Field | Type | Meaning |
|---:|---|---|---|
| 0 | `magic` | 8 B | `CBLPCMF1` |
| 8 | `version` | u32 | major/minor packed |
| 12 | `header_bytes` | u32 | header size |
| 16 | `flags` | u32 | endian/compression/topology |
| 20 | `joint_count` | u16 | J |
| 22 | `basis_dim` | u16 | d |
| 24 | `primitive_count` | u16 | K |
| 26 | `pattern_count` | u16 | P |
| 28 | `control_dim` | u16 | D |
| 30 | `top_k` | u8 | k |
| 31 | `limb_capacity` | u8 | L=8 |
| 32 | `sole_points_per_foot` | u8 | 4 |
| 33 | `contact_frame_capacity` | u8 | 32 |
| 34 | `reserved` | u16 | 0 |
| 36 | `skeleton_id` | u32 | stable skeleton/topology id |
| 40 | `basis_offset` / `position`, `coefficients_offset` / `count` | u64 | B/C data |
| … | anchors, metric, temperature, patterns, coverage, contact frames, topology, style, checksum | u64/u32/f32 | sections |

Every section has `offset`, `count`, `stride`; the loader validates bounds, alignment, version, counts, finite values, and checksum before use. Unknown version/flags are rejected, not guessed. The checksum covers the header and all sections. The loader assigns the runtime `FieldEpoch` and rejects `SkeletonId`/capacity mismatches before the swap.

The contact-frame section is indexed by `ContactPointId ∈ [0,32)`: each entry has `LimbId`, `SolePointIndex`, `FrameId`, `PlaneId`, local point, normal, and gradient. `PlaneId` references one of the 8 per-limb support planes; `FrameId` is the per-point frame. Per-point frames are not stored in the support-plane table. Unloaded points are not in the load-QP active set.

## Build pipeline

1. Select canonical cycles/key poses by a coverage grid over the query dimensions (speed, yaw rate, lateral velocity, aim, support normal, step height, phase, load, style).
2. Annotate per-limb contact patterns (discrete windows, duty, order), foot frames, root targets, support planes.
3. Normalize phase; resample at the tick rate; build the pose basis `B` and coefficients `C_i(phi)`.
4. Place control anchors `z_i` and fit `W`, `tau`, top-k. Check partition-of-unity, no negative weights, top-k boundary continuity, and phase-warp monotonicity.
5. Build coverage metadata over the query distribution: for each cell, count, nearest anchors, expected support pattern, validity; define a fallback cell.
6. Build style anchors and topology/retarget maps.
7. Evaluate quality-vs-clips and leave-one-clip-out; reject if the declared quality delta is missed.

## Versioning and migration

| Change | Rule |
|---|---|
| Additive field/section | Minor bump; old readers reject unknown fields by length/version, new readers accept old defaults |
| Layout or capacity change | Major bump; no in-place migration |
| Pattern compatibility/retarget/style change | New field content hash and `SkeletonId` check; old cached decisions invalidated |
| Checksum | Covers header and every section; a mismatch rejects the asset |

`cbl-field validate` returns stable error codes: `schema`, `version`, `checksum`, `capacity`, `skeleton`, `annotation`, `compatibility`, `coverage`, `frame`, and `provenance`, with a per-section/per-limb diagnostic. A failed validation builds nothing and keeps the old field.

## Coverage and continuity

A query cell is a bin over speed, yaw rate, lateral velocity, aim, support normal, step height, phase, load, and style, using profile-scaled widths. The minimum bin resolution is 0.1 m/s speed, 0.1 rad/s yaw rate, 0.05 m step height, and 5 degrees support-normal angle; finer bins are merged, not invented. Cell weight is the expected-use distribution of the target gameplay set, not a uniform grid. The reconstruction error of cell `c` is

```text
e_c = mean_sample( ||p - p_ref|| / H
                  + w_phase * |phase - phase_ref|
                  + w_contact * ||sole - sole_ref|| / foot_length )
```

where `H` is body height and `p_ref` is the reference clip pose at the same phase. A cell is valid when its nearest pattern is valid and `e_c <= e_max`; `e_max` defaults to 2% of body height and is scaled by the morphology profile. Coverage is the weighted fraction of valid cells and is reported per axis (direction, speed, aim, terrain), with the worst cell and worst axis, not only the mean. A fixed holdout query set is built before fitting and is never used for anchor placement; contact-timing error (ticks) and penetration depth (m) are reported per holdout cell.

The quality delta is defined against the same clips on the same query set: `delta_e = (e_field - e_clip) / max(e_clip, e_epsilon)`. The design target is `delta_e <= 0.05` with at most one tick contact-timing error and no penetration regression. These are design thresholds, not measured results. A 95% valid-cell fraction is a planning reference, not a gate.

**Cycle-direction rule.** A cycle covers a direction only if it was authored/annotated for that direction, or if a validated mirror/rotation/retarget map covers it. Otherwise the number of cycles scales with the direction count. Twenty cycles are not assumed to cover eight directions; the coverage grid reports the direction cells that exist, and absent cells fall back.

- **Partition of unity:** weights are non-negative and sum to 1 within a quantum; top-k renormalizes; a top-k insertion at the boundary is smoothed or hysteresis-gated.
- **Phase warp:** monotonic within an epoch; bounded correction; a warp beyond the bound releases the anchor and flags `PhaseConflict`.
- **Fallback:** outside coverage, hold the nearest valid pattern/pose and mark low confidence; never invent a contact or a foothold.

## Authoring schema

The field asset carries these minimal blocks; each has an offset/count/stride, version, and checksum contribution.

| Block | Fields | Capacity |
|---|---|---|
| `patterns.compatibility` | allowed `(ContactRegimeId, DirectionId, TerrainId)` tuples, fallback order, hysteresis | 256 tuples |
| `RetargetMap` | source/target `SkeletonId`, limb-role map, joint map, foot frame, reach/scale | 8 limbs, 128 joints |
| `Style` | style anchors, stride, clearance, pelvis, arm/torso offsets, blend weights | 32 anchors |
| `CoverageBlock` | query cells, expected-use weights, reconstruction error, contact-timing error, penetration, nearest pattern | 4096 cells |
| `LDF.Gait[]` | phase offsets, duty, stride, support polygon, pattern id | 64 entries |
| `LDF.Style[]` | style id and parameters | 64 entries |
| `LDF.ForceSite[]` | limb, force, direction, windup, follow-through, brake, slip limit | 128 entries |

The LDF sub-schemas are required for `MorphologyProfile` (contract) and:

- `LocomotionPattern` (regime, balance, posture, force/power envelope, traction, contact gate, support policy);
- `TurnConstraint` (turn curve, pivot, yaw-rate cap);
- `ImpulseProfile` (force cap, charge, hold, release, budget, phase mask);
- `MediumResponse` (gravity, buoyancy, drag, friction, resistance);
- `Gait` (phase offsets, duty, stride, support polygon, pattern id);
- `ForceSite` (per-limb force, direction, windup, follow-through, brake, slip limit);
- `Style` (stride, clearance, pelvis, arm swing, torso lean, style anchors).

Per-limb force sites leave host tuning; they are LDF data and are carried to the PCMF through the motion-contract force channel.

## Contact annotation and provenance

The build requires a contact annotation per clip and limb:

| Field | Content |
|---|---|
| `ClipId`, `SourceHash`, `License` | Source identity and provenance; a clip without provenance is rejected |
| `LimbId`, `SolePointIndex` | Limb and sole point the annotation applies to |
| `PlantTick`, `ReleaseTick`, `Duty` | Contact window in ticks/phase; one producer feeds the pattern |
| `PlaneId`, `Normal`, `Gradient`, `SupportArea` | Contact frame and support patch |
| `FootRoll`, `Clearance`, `Confidence` | Roll event, swing clearance, annotation confidence |
| `ToolVersion`, `Annotator` | Authoring tool and annotator identity |

The annotation file is versioned and hashed. The build records the source hash, annotation hash, tool version, and field checksum in the asset provenance block. A validation command (`cbl-field validate`) checks schema, provenance, limb/sole ranges, window consistency, and contact-frame ids; it returns nonzero and prints per-limb diagnostics on failure. A field without valid annotations is not built, not silently filled from a default.

## Hot reload

- Load/build into a new field, validate checksum/`SkeletonId`/capacity, assign a pending `FieldEpoch`, and mark it `Pending`. The old field stays live.
- Each job or plan that reads a field acquires a reference on its epoch. The loader waits for all jobs on the old epoch to quiesce (refcount zero) before the atomic swap at a tick boundary. A job never mixes epochs within one decision.
- A swap increments `FieldEpoch`; the query/report carries the new epoch, and anchors are reconciled by the contact plan/phase epoch, not silently kept across a pattern/topology change.
- After the swap, the old field is reclaimed only when its refcount is zero; a pending load that fails keeps the old field and reports, with no partial asset.
- Invalidate cached decisions (top-k, coverage, pattern, contact frames) on swap; replay records `FieldEpoch`, `SkeletonId`, and the field geometry hash.

## Acceptance

- Header/version/checksum/bounds validation rejects malformed/truncated assets and capacity or `SkeletonId` mismatches.
- `SkeletonId` and the runtime `FieldEpoch` survive query/report transport and replay.
- Contact patterns are discrete; no fractional support; pattern changes have hysteresis/events.
- Contact-frame transport covers 8 limbs x 4 sole points without reusing support-plane capacity.
- Coverage is reported with the cell error metric above and the expected-use distribution; a future 95% target is a planning reference, not a claim.
- Quality-vs-clips/leave-one-clip-out use the `delta_e <= 0.05` design target and the cycle-direction rule; memory planning reference is at most 2 MB.
- Hot reload is atomic and deterministic at the swap tick.
- Per-limb force sites are present in LDF and survive the contract.
- Contact annotations have schema/provenance, and `cbl-field validate` rejects missing or inconsistent annotations.
- Dynamic multi-leg patterns are authored as data with phase/duty/retarget maps; the static six-leg slice is not presented as dynamic locomotion.

## Related documents

- [Motion adaptation](MotionAdaptation.md): field/solve.
- [Phase model](PhaseModel.md): pattern/phase.
- [Motion contract](Contract.md): fields/validation.
- [LDF schema](../Reference/LdfSchema.md): authoring format.
