# Field asset

The PCMF field is one compact binary asset: the pose field and the discrete contact patterns the animation layer
evaluates. This page defines the header, the sections, the authoring blocks, coverage, topology, the content hash, and
hot reload. The evaluator is in [Animation](Animation.md); the representation is in
[Motion adaptation](MotionAdaptation.md).

The binary layout, capacities, and coverage rules below are the asset contract; a host may also build a procedural
field from the same primitives.

## What the asset carries

The asset carries the pose field (basis, coefficients, phase keys, anchors, metric, temperature, top-k), the
discrete patterns and their compatibility table, the coverage cells, the topology and retarget map, the style
block, the contact frames, and the checksum. It carries no body state, plan, anchor, correction, drive value,
live contact window, clip database, or per-limb force.

The drive data is not in this asset. The kernel's drive data is the per-animation contact-row table derived from
the designer profile, plus the media and contact-policy rows from the project tuning
([Profile bank](../Reference/LdfSchema.md), [Locomotion profile](../Reference/LocomotionProfile.md),
[Project config](../Reference/ProjectConfig.md)). Per-limb `NormalLoad`, `Traction`, `DeliveredImpulse`, and `RemainingImpulse`
arrive in the motion query; the asset stores no per-limb force and overrides none of them.

## Header

Little-endian, aligned, fixed-size, and zero-padded; `header_bytes` locates the first section.

| Offset | Field | Type | Meaning |
|---:|---|---|---|
| 0 | `magic` | 8 B | `CBLPCMF` followed by one zero byte |
| 8 | `header_bytes` | u32 | Header size |
| 12 | `flags` | u32 | Endian, compression, and topology flags; an unknown flag is rejected |
| 16 | `joint_count` | u16 | `J` |
| 18 | `basis_dim` | u16 | `d` |
| 20 | `primitive_count` | u16 | `K` |
| 22 | `pattern_count` | u16 | `P` |
| 24 | `control_dim` | u16 | `D` |
| 26 | `top_k` | u8 | `k` |
| 27 | `limb_capacity` | u8 | `L = 8` |
| 28 | `sole_points_per_foot` | u8 | 4 |
| 29 | `contact_frame_capacity` | u8 | 32 |
| 32 | `skeleton_id` | u32 | Stable skeleton and topology id |
| 36 | `sections` | `SectionDesc[]` | Descriptor per section: type, offset, count, stride |

## Sections

Every section is located by its descriptor, never by a hard-coded offset. The loader validates alignment, bounds,
count caps, finiteness, the content hash, and the checksum before use.

| Section | Content | Invariant |
|---|---|---|
| Basis | `B`, `J x d` floats | `d <= J`; finite |
| Coefficients | `C_i(phi)`, `d` floats per primitive per phase key | keys ordered, phase in `[0,1)` |
| Anchors | `z_i`, one control anchor per primitive, plus the per-dimension mean and standard deviation | normalized control space |
| Metric | `W`, diagonal or learned | positive definite |
| Temperature | `tau` and the blend count | `tau > 0`; `1 <= k <= K` |
| Patterns | per-limb windows, offsets, order, duty, and pattern ids | discrete support; one window per limb |
| Coverage | cells, expected-use weights, error, contact-timing error, penetration, nearest pattern | at most 4096 cells |
| Frames | contact frames indexed by `ContactPointId` | 32 points, 4 sole points, 8 limbs |
| Topology | joint map, limb-role mask, foot frames, reach and scale, morphology profile | sizes match the header |
| Checksum | 64-bit checksum over the header and every section | a mismatch rejects the asset |

`P_i(phi) = B C_i(phi) + mean`; the basis and coefficients are shared, so a character stores its skeleton bind
data and per-character state rather than another copy of the field. The weights are
`w_i(z) = exp(-|| W (z - z_i) ||^2 / tau)`, cut to the top `k` and renormalized. The build fits `z_i`, `W`, and
`tau`, then checks partition of unity, non-negative weights, top-k boundary continuity, and phase-warp monotonicity.

## Discrete patterns

A pattern is the tuple of regime, direction, and terrain. The asset stores `P` patterns, each with per-limb phase
offsets, plant and release windows, order, and duty, plus the compatibility table over the tuple. Selection runs per
tick with hysteresis; the asset supplies the allowed tuples and the fallback order, terrain then direction then regime.

Pose weights never multiply a support bit into a fractional value: a pattern change is a contact event with a
bounded transition. The selected pattern is the single live producer of the contact window; the stored windows are
annotation data, not a second live window. A pattern change drafts a contact plan, and only a committed change
advances the plan id and phase epoch.

## Coverage

A query cell is a bin over speed, yaw rate, lateral velocity, aim, support normal, step height, phase, load, and
style, at minimum 0.1 m/s, 0.1 rad/s, 0.05 m step height, and 5 degrees of support-normal angle; finer bins
are merged, not invented. Cell weight is the expected-use distribution of the target gameplay set, not a uniform
grid. The error of cell `c` is

```text
e_c = mean_sample( ||p - p_ref|| / H
                  + w_phase * |phase - phase_ref|
                  + w_contact * ||sole - sole_ref|| / foot_length )
```

where `H` is body height and `p_ref` is the reference clip pose at the same phase. A cell is valid when its
nearest pattern is valid and `e_c <= e_max`; `e_max` defaults to 2% of body height and scales with the morphology
profile. Coverage is the weighted fraction of valid cells, reported per axis with the worst cell and the worst
axis. The holdout query set is fixed before fitting and never places an anchor; contact-timing error in ticks and
penetration in metres are reported per holdout cell. Outside coverage, the field holds the nearest valid pattern
and pose, marks low confidence, and never invents a contact or a foothold.

The quality delta against the same clips is `delta_e = (e_field - e_clip) / max(e_clip, eps)`. The design target is
`delta_e <= 0.05` with at most one tick of contact-timing error and no penetration regression; a 95% valid-cell
fraction is a planning reference, not a gate. A cycle covers a direction only when it was authored for that
direction or a validated mirror, rotation, or retarget map covers it; absent cells fall back.

## Topology, retarget, and skeleton id

`SkeletonId` is a stable content id for the skeleton and topology the field targets; a field or plan whose
`SkeletonId` does not match the character is rejected. `FieldEpoch` is a runtime epoch assigned on load and
incremented on an atomic swap; the query, the report, and replay carry it, and the asset does not bake it in. A
stale epoch invalidates cached top-k, coverage, pattern, and contact-frame decisions.

The retarget map carries the source and target `SkeletonId`, the limb-role map, the joint map, the foot frame, and
reach and scale. A non-humanoid asset supplies the same blocks and a limb-role map; the layer has no species branch.

## Contact frames

The contact-frame section is indexed by `ContactPointId` in `[0, 32)`. Each entry carries `LimbId`, `SolePointIndex`,
`FrameId`, `PlaneId`, the local point, the normal, and the gradient. `PlaneId` references one of the eight per-limb
support planes; `FrameId` is the per-point frame, and per-point frames are not stored in the support-plane table.
An unloaded point stays outside the load solver's active set; the contract transports 8 limbs by 4 sole points
without reusing support-plane capacity ([Motion contract](Contract.md)).

## Authoring blocks

Each block has an offset, count, stride, a fixed format tag, and a checksum contribution; the validator rejects
capacity, reference, and coverage violations before use.

| Block | Fields | Capacity |
|---|---|---|
| `patterns.compatibility` | allowed `(ContactRegimeId, DirectionId, TerrainId)` tuples, fallback order, hysteresis | 256 tuples |
| `RetargetMap` | source and target `SkeletonId`, limb-role map, joint map, foot frame, reach and scale | 8 limbs, 128 joints |
| `Style` | style anchors, stride, clearance, pelvis and arm/torso offsets, blend weights | 32 anchors |
| `CoverageBlock` | query cells, expected-use weights, reconstruction error, contact-timing error, penetration, nearest pattern | 4096 cells |

Contact annotation is a separate annotated file, one record per clip and limb: source identity and license, limb
and sole point, plant and release ticks, duty, plane and normal, foot roll and clearance, confidence, tool, and
annotator. The build hashes it with the field; `cbl-field validate` rejects a clip without provenance.

## Content identity and hot reload

| Change | Rule |
|---|---|
| Additive section | Fixed magic, new content hash; a reader rejects unknown fields by length and hash |
| Layout or capacity change | New content hash; the asset is rebaked, and the field is rejected if it does not match |
| Pattern, retarget, or style change | New content hash and `SkeletonId` check; cached decisions invalidated |
| Checksum mismatch | The asset is rejected and nothing is loaded |

- Build and validate into a new field, assign a pending `FieldEpoch`, and keep the live field.
- Each job or plan acquires a reference on its epoch. The loader waits for all jobs on the old epoch to quiesce,
  then swaps at a tick boundary; a job never mixes epochs within one decision.
- After the swap, invalidate the cached decisions and reclaim the old field when its reference count reaches zero.
- A failed load keeps the live field and reports; replay records `FieldEpoch`, `SkeletonId`, and the geometry hash.

## Related documents

- [Animation](Animation.md): the evaluator and the report.
- [Motion adaptation](MotionAdaptation.md): the field representation and solve.
- [Phase model](PhaseModel.md): pattern selection, windows, and events.
- [Motion contract](Contract.md): the fields the asset feeds and the transport limits.
- [Profile bank](../Reference/LdfSchema.md): the drive rows derived from the designer profile.
- [Status](Status.md): the canonical matrix.
