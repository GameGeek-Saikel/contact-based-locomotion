# Host integration

Deliverables and steps for integrating CBL into a host engine.

## Deliverables

| Deliverable | Location | Purpose |
|---|---|---|
| `CollisionSnapshot` | `Cbl/Core/Contacts/Snapshot.h` | Host query results; the kernel reads it only |
| `ProbeRequestBatch` | `Cbl/Core/Contacts/ProbeRequest.h` | Batched probe queries |
| `SweepHit` | `Cbl/Core/Contacts/Slide.h` | Sweep hit: time, point, normal, material |
| `HostConvention` | `Cbl/Core/Contacts/HostConvention.h` | Engine axis and unit mapping |

## Integration steps

1. Run `ProbeRequestBatch` against the engine physics world and fill a `CollisionSnapshot`.
2. Pass the snapshot, `AuthorityGrant`, and `MotionIntent` to `Physics::Step` or `Contacts::StepWithContacts`.
3. Give each `SlideCommand` to a host sweep and read the `SweepHit`. Repeat until the move completes.
4. Apply `TeleportEvent` and the final `CanonicalState`.
5. Update animation contact and support data from the same snapshot.

## Contact surface velocity

A support-phase foot sub-body is not a static rigid body: the foot moves backward relative to the body. The host can set `DemoProbePosition::SurfaceVelocity` (kernel frame, 1/2^16 m/s) for each probe. `StepDemoHostCharacter` adds it to `ContactCold::SurfaceVelocity` for the probes that touch during that step. Friction then acts on the real slip between foot and ground instead of treating the body as sliding on the ground. Moving platforms use the same field. Without it, rigid-body friction removes walking speed at `mu * N` every step.

The reference geometry API has two surface-velocity scales. The kernel entry point accepts 1/2^16 m/s; the host geometry entry points accept 1/2^24 host units per second. The scales differ by 256, and mixing them does not raise an error.

## Snapshot rules

- Storage: flat hot and cold pools plus one index per actor, with two-level capacity truncation.
- Write order: ascending actor ID, then probe index.
- Content hash: `ContentHash` covers the snapshot content and does not change with write order.
- Capacity: default `CollisionSnapshotT<64, 512>`; `cbl_snapshot_bytes` returns the byte size.
- Version: `SchemaVersion` validates the layout.
- Validation: call `Contacts::ValidateSnapshot` before submission and assert `SnapshotError::None`. C hosts use `cbl_validate_snapshot` and `CblStatus_Ok`.

## Engine conventions

| Engine | Up axis | Forward axis | Unit |
|---|---|---|---|
| Unity | +Y | +Z | m |
| Godot | +Y | -Z | m |
| Unreal | +Z | +X | cm |

Constructors: `MakeUnityConvention()`, `MakeGodotConvention()`, and `MakeUnrealConvention()`.

## Reference adapters

| Target | Purpose |
|---|---|
| `Demo/Reference/Host/Geometry` | Reference geometry queries: ground regions, AABBs, triangles, sphere and box sweeps |
| `Demo/Reference/Host/Backend` | Engine-independent backend: probe, snapshot, support, solve, containment sweep |

## Implementation rules

- Probe queries and shape sweeps use the same physics world.
- Submit snapshots at physics tick boundaries. Animation reads the snapshot from the same tick.
- Write moving-platform surface velocity into the contact point.
- Aggregate normals and apply hysteresis on uneven ground.
- Physics substeps are independent of the kernel rate. The kernel integrates with a fixed `dt`.
- Same-machine bitwise equality requires fixed input, fixed order, and a fixed floating-point mode.
- Cross-machine bitwise equality uses the fixed-point kernel path.

## Verification

End-to-end constraints and the coverage list are in `Test/Host/` and [Testing](../Testing/README.md).
