# Field asset

The PCMF field is a compact, versioned asset. This page defines its binary format, build pipeline, contact-pattern separation, coverage metric, and hot-reload rules. It is the missing authoring/data plane for the design.

## Separation of pose and contact

The field does **not** blend contact bits. It stores:

1. **Pose field:** phase-parameterized pose primitives, coefficients, basis, style anchors.
2. **Contact patterns:** a small discrete set of per-limb windows/offsets/order/duty. Each pattern has an id; the PCMF selects one pattern (hysteresis), then blends poses inside it.
3. **Control anchors:** `z_i`, metric `W`, temperature `tau`, top-k.
4. **Coverage metadata:** query-space cells, counts, nearest anchors, validity/fallback flags.
5. **Topology/retarget:** limb-role mask, skeleton joint map, foot frame, reach/scale profile.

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
| 31 | `reserved` | u8 | 0 |
| 32 | `basis_offset` / `position`, `coefficients_offset` / `count` | u64 | B/C data |
| … | anchors, metric, temperature, patterns, coverage, topology, style, checksum | u64/u32/f32 | sections |

Every section has `offset`, `count`, `stride`; the loader validates bounds, alignment, version, counts, finite values, and checksum before use. Unknown version/flags are rejected, not guessed. The checksum covers the header and all sections.

## Build pipeline

1. Select canonical cycles/key poses by a coverage grid over the query dimensions (speed, yaw rate, lateral velocity, aim, support normal, step height, phase, load, style).
2. Annotate per-limb contact patterns (discrete windows, duty, order), foot frames, root targets, support planes.
3. Normalize phase; resample at the tick rate; build the pose basis `B` and coefficients `C_i(phi)`.
4. Place control anchors `z_i` and fit `W`, `tau`, top-k. Check partition-of-unity, no negative weights, top-k boundary continuity, and phase-warp monotonicity.
5. Build coverage metadata over the query distribution: for each cell, count, nearest anchors, expected support pattern, validity; define a fallback cell.
6. Build style anchors and topology/retarget maps.
7. Evaluate quality-vs-clips and leave-one-clip-out; reject if the declared review delta is missed.

## Coverage and continuity

- **Coverage metric:** fraction of query cells with a valid nearest pattern and a bounded reconstruction error; reported per dimension (direction, speed, aim, terrain) and weighted by expected use.
- **Partition of unity:** weights are non-negative and sum to 1 within a quantum; top-k renormalizes; a top-k insertion at the boundary is smoothed or hysteresis-gated.
- **Phase warp:** monotonic within an epoch; bounded correction; a warp beyond the bound releases the anchor and flags `PhaseConflict`.
- **Fallback:** outside coverage, hold the nearest valid pattern/pose and mark low confidence; never invent a contact or a foothold.

## Authoring schema

The LDF sub-schemas are required for:

- `LocomotionPattern` (regime, balance, posture, force/power envelope, traction, contact gate, support policy);
- `TurnConstraint` (turn curve, pivot, yaw-rate cap);
- `ImpulseProfile` (force cap, charge, hold, release, budget, phase mask);
- `MediumResponse` (gravity, buoyancy, drag, friction, resistance);
- `Gait` (phase offsets, duty, stride, support polygon, pattern id);
- `ForceSite` (per-limb force, direction, windup, follow-through, brake, slip limit);
- `Style` (stride, clearance, pelvis, arm swing, torso lean, style anchors).

Per-limb force sites leave host tuning; they are LDF data and are carried to the PCMF through the contract-v2 force channel.

## Hot reload

- Load/build into a new field, validate and checksum, then atomically swap at a tick boundary.
- A swap increments `FieldEpoch`; anchors are reconciled by the contact plan/phase epoch, not silently kept across a pattern/topology change.
- A failed swap keeps the old field and reports; no partial asset.
- Invalidate cached decisions (top-k, coverage, pattern) on swap; replay records `FieldEpoch`.

## Acceptance

- Header/version/checksum/bounds validation rejects malformed/truncated assets.
- Contact patterns are discrete; no fractional support; pattern changes have hysteresis/events.
- Coverage metric and fallback are reported; the 95% gate is measured, not asserted.
- Quality-vs-clips/leave-one-clip-out are reported; memory is at most 2 MB.
- Hot reload is atomic and deterministic at the swap tick.
- Per-limb force sites are present in LDF and survive the contract.

## Related documents

- [Motion adaptation](MotionAdaptation.md): field/solve.
- [Phase model](PhaseModel.md): pattern/phase.
- [Contract v2](ContractV2.md): fields/validation.
- [LDF schema](../Reference/LdfSchema.md): authoring format.
- [Architecture review](ArchitectureReview.md): findings F10, F12.
