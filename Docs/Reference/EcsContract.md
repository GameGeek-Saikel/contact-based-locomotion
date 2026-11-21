# ECS contract

The host engine owns entities, archetypes, queries, and scheduling. This repository delivers cross-engine contracts and a conformance kit.

## Deliverables

| Deliverable | Location | Purpose |
|---|---|---|
| Component contract | `Cbl/Ecs/ComponentContract.h` | IDs, names, size, alignment, POD flags, units |
| System contract | `Cbl/Ecs/SystemContract.h` | Stages, `OrderKey`, read and write masks, deterministic flag |
| Conformance kit | `Test/Ecs/ConformanceKitTest.cpp` | AoS, packed bytes, and chunked storage produce the same state hash |

## Components

| ID | Name | Size | Unit |
|---|---|---|---|
| `ComponentId::CanonicalState` | `CanonicalState` | 48 B | Position 1/4096 m, speed 1/65536 m/s, direction, 15-bit fraction, yaw rate 1/65536 rad/s, mass 1 g |
| `ComponentId::InputSnapshot` | `InputSnapshot` | 8 B | Normalized axes [-1, 1], charge [0, 1], button mask |
| `ComponentId::Intent` | `MotionIntent` | 64 B | Desired direction, desired speed in m/s, yaw rate in rad/s, charge [0, 1] |
| `ComponentId::WorkingState` | `WorkingState` | host-defined | Per-step residual/error-feedback state; required for rollback/replay |
| `ComponentId::PCMFState` | `PCMFState` | host-defined | Pose/phase/plan/anchors/force response/prediction debt/LOD decisions |

Every type is trivially copyable, standard layout, and canonical-serializable.

## System table

| Stage | System | `OrderKey` | Reads | Writes |
|---|---|---|---|---|
| `Input` | `MergeInputSnapshot` | 10 | - | `InputSnapshot` |
| `Intent` | `ResolveIntent` | 10 | `InputSnapshot` | `Intent` |
| `Impulse` | `ProjectEnergyBudget` | 10 | `CanonicalState` | - |
| `Impulse` | `IntegrateMomentum` | 20 | `CanonicalState`, `InputSnapshot` | `CanonicalState` |
| `Impulse` | `RelockQuantizedState` | 30 | `CanonicalState` | `CanonicalState` |

Stages are declared in order: `Input`, `Intent`, `Authority`, `Impulse`, `Contact`, `Animation`.

The `Animation` stage runs the PCMF predict/validate/evaluate/correct sequence. The host must store `WorkingState` and `PCMFState` in the replay/rollback snapshot; a canonical state alone is not a sufficient statistic. Determinism scope (kernel fixed-point vs PCMF decision replay) is in [Motion contract](../Architecture/Contract.md).

## Rules

1. `ComponentId` values are assigned in append order. Changing an ID requires a replay-format version bump.
2. Execution order is ascending `(Stage, OrderKey)` and is independent of registration order.
3. `OrderKey` is unique within a stage.
4. Systems in the same stage with overlapping writes run serially in `OrderKey` order. Systems with disjoint read and write sets may run in parallel. The contract exposes the masks; host wiring enforces the schedule.
5. Kernel systems set `Deterministic = true`. `ValidateSystemTable` rejects a false value.
6. Each system reads or writes at least one component.
7. The system table must contain one entry for every non-`None` `SystemId`.
8. Call `Ecs::ValidateComponentSchemas()` and `Ecs::ValidateSystemTable()` during wiring.

## Integration

1. Declare `Physics::CanonicalState` (48 B), `Locomotion::InputSnapshot` (8 B), and `Locomotion::MotionIntent` (64 B) as host components. Preserve the byte layouts.
2. Register systems by `(Stage, OrderKey)` from the system table.
3. Allocate read-only and writable views from the `Reads` and `Writes` masks.
4. Compare state hashes with the conformance kit.

For engine axis and unit mapping, see [HostIntegration.md](HostIntegration.md).
