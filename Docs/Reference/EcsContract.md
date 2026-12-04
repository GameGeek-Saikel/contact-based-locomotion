# ECS contract

The component and system identities a host may use to map the kernel into an entity-component schedule. The kernel does
not implement an ECS; it defines stable identities, access sets, and order keys. `StepDrive` is the reference
implementation of the same order.

## 1. Components

| Id | Component | Content |
|---|---|---|
| 1 | `CanonicalState` | The 48-byte quantized body state |
| 2 | `InputSnapshot` | The 8-byte merged input |
| 3 | `Intent` | The per-tick direction, magnitude, movement-input presence, turn request |
| 4 | `DriveDirective` | The committed active animation IDs, Q16 weights, contact indices, release ticks |
| 5 | `DrivePlantSet` | The persistent per-limb plant records |
| 6 | `DriveMemory` | The transition-brake memory: previous intent and movement-input presence |
| 7 | `FacingState` | The accounted yaw and the angular ledger |
| 8 | `DriveEnergyLedger` | The twelve work rows and the closure flags |
| 9 | `DriveStepResult` | The fixed step, plant set, resolved limbs, facing, ledger, and flags |

A component id is append-only. An id is never reused or renumbered; a change is a replay-format break. Every component
is trivially copyable, standard-layout, and fixed-capacity. The size and alignment are the compiled values, asserted by
the build; the table lists identity and content, not a hand-maintained byte count.

## 2. Systems

| Id | System | Stage | Order key | Reads | Writes |
|---|---|---|---|---|---|
| 1 | `MergeInputSnapshot` | Input | 10 | Raw samples | `InputSnapshot` |
| 2 | `ResolveIntent` | Intent | 10 | `InputSnapshot` | `Intent` |
| 3 | `IntegrateMomentum` | Impulse | 40 | `CanonicalState`, `DriveStepResult`, `InputSnapshot` | `CanonicalState` |
| 4 | `RelockQuantizedState` | Impulse | 50 | `CanonicalState` | `CanonicalState` |
| 5 | `CommitDirective` | Intent | 20 | `Intent` | `DriveDirective` |
| 6 | `AdvancePlants` | Impulse | 10 | `Intent`, `DriveDirective` | `DrivePlantSet` |
| 7 | `ResolveDrive` | Impulse | 20 | `CanonicalState`, `DrivePlantSet`, `DriveDirective` | `DriveStepResult`, `DriveEnergyLedger` |
| 8 | `AdvanceFacing` | Impulse | 30 | `CanonicalState`, `DriveStepResult` | `FacingState` |

The order is `(Stage, OrderKey)`; registration order is irrelevant. A duplicate order key in one stage is a schema
error. A system that writes no component or reads no component is a schema error. Every kernel system is deterministic.

## 3. Rules

- Ids are append-only; a new component or system takes the next free id.
- The table holds one entry for every non-`None` id; a missing entry fails a compile-time assertion.
- Access sets are declarations, not an executor. A host that runs the systems checks its own read/write conflicts.
- The kernel does not allocate a world, a schedule, or a query. A host maps its own ECS to these identities.
- A system that is not in the table is host-defined; it must not write a kernel component.

## 4. Relation to `StepDrive`

`StepDrive` runs the same stages in the same order without an ECS. A host that maps the components and systems must
produce the same state hash for the same input, directive, and evidence. The ECS view is a host convenience; it is not
a second implementation of the physics.

## Related documents

- [Kernel architecture](KernelArchitecture.md): the module layout.
- [Drive model](../Architecture/DriveModel.md): the order the systems mirror.
- [Motion contract](../Architecture/Contract.md): the blocks.
