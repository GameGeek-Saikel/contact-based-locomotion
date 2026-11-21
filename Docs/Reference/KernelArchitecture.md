# Kernel architecture

Kernel modules, dependencies, and tick stages.

## Modules

| Module | Namespace | Content |
|---|---|---|
| `Cbl/Core/Contacts` | `Cbl::Kernel::Contacts` | Snapshots, probes, support, budget, solve, peer coupling, collide-and-slide |
| `Cbl/Coupling` | `Cbl::Kernel::Coupling` | Motion contract blocks, `CouplingScheduler` (latch), `MotionScheduler` (plan/predict/correct/lease), `AnimGaitState`, `PoseOffsetLedger`, foot-slip ratio |
| `Cbl/Animation/Pcmf` | `Cbl::Pcmf` | PCMF prototype: field, pattern, phase, planner, contact solve, pose/report, null backend |
| `Cbl/Core/Data` | `Cbl::Kernel::Data` | LDF schema, validation, and binary bake |
| `Cbl/Core/Locomotion` | `Cbl::Kernel::Locomotion` | Authority, input merge, intent, impulse profiles, locomotion patterns |
| `Cbl/Core/Physics` | `Cbl::Kernel::Physics` | Canonical state, working state, media, energy budget, floating-point and fixed-point integrators |
| `Cbl/Core/Replay` | `Cbl::Kernel::Replay` | XXH64, state hash, replay frame |
| `Cbl/Core/Time` | `Cbl::Kernel::Time` | Physics rate, submission rate, tick clock, step schedule |
| `Cbl/Math` | `Cbl::Kernel::Math` | Quanta, quantization, fixed-point arithmetic, scalar aliases |
| `Cbl/Ecs` | `Cbl::Kernel::Ecs` | Component and system contracts |
| `Cbl/Abi` | C symbols | Stable C ABI facade |

Public entry: `Cbl/Cbl.h`. C ABI entry: `Cbl/Abi/CblAbi.h`.

The kernel builds as `CBLKernel` with the alias `CBL::Kernel`. The coupling layer builds as `CBLCoupling` (`CBL::Coupling`); the PCMF animation layer builds as `CBLPcmf` (`CBL::Pcmf`). The kernel does not link the animation backend.

## Dependencies

| Module | Depends on |
|---|---|
| `Abi` | `Contacts`, `Locomotion`, `Physics`, `Replay` |
| `Contacts` | `Math`, `Replay`, `Time`, `Physics` |
| `Contacts/Solve` | `Locomotion`, `Physics` |
| `Locomotion` | `Contacts`, `Math`, `Physics` |
| `Coupling` | `Math` (the scheduler is a sibling layer, not a kernel subsystem) |
| `Pcmf` | `Coupling` contract; the coupling target carries `Cbl/Math` helpers link-only, so the effective link closure includes the kernel |
| `Data` | `Locomotion`, `Physics`, `Replay` |
| `Ecs` | `Physics`, `Locomotion` |
| `Replay` | `Physics`, `Locomotion`, `Math` |
| `Physics` | `Math`, `Time` |
| `Time` | `Math` |
| `Math` | None within the kernel |

Rules:

- `Cbl/` compiles and runs the kernel tests without engine dependencies.
- The kernel link closure contains CNL and xxHash.
- `Math/` is the lowest layer. `Time/` depends only on `Math/`.
- `Demo/Reference/Host/Geometry` and `Demo/Reference/Host/Backend` are reference adapters. They are built with the kernel and are not installed.
- The borrowed animation runtime and the kernel animation bridge live outside `Cbl/`; the target PCMF animation layer is under `Cbl/Animation/Pcmf`.

## Tick stages

| Stage | System or entry point |
|---|---|
| Input | `MergeInputSnapshot` |
| Intent | `ResolveIntent` |
| Authority | `Arbitrate` |
| Contact | `BuildContactBudget`, `SolveContacts` |
| Impulse | `ProjectEnergyBudget`, `IntegrateMomentum`, `RelockQuantizedState` |

`Contacts::StepWithContacts` runs the contact solve and then the step. `Physics::StepAuthorized` runs integration without an additional power projection.

The ECS system table registers `MergeInputSnapshot`, `ResolveIntent`, `ProjectEnergyBudget`, `IntegrateMomentum`, and `RelockQuantizedState` with explicit `OrderKey` values. See [EcsContract.md](EcsContract.md). The frame order is in [FramePipeline.md](../Architecture/FramePipeline.md).

## Invariants

| Invariant | Evidence |
|---|---|
| Identical input sequences produce identical state sequences | Replay, golden vectors, tick-rate matrix |
| State has value semantics; `Step` is a pure function | Static checks, rollback tests |
| The physics rate is constant; submission rate and render rate are independent | `StepSchedule` |
| Friction angle decides standing versus sliding | Contact budget and slope acceptance tests |
| State layout and C ABI are stable | POD assertions, C ABI tests |
