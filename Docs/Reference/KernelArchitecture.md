# Kernel architecture

The module layout, the dependency rules, and the files that implement one tick. The kernel is engine-agnostic and
contains no animation backend, no asset names, and no heap allocation in the tick path.

## 1. Modules

| Module | Content | Depends on |
|---|---|---|
| `Cbl/Math` | Quantized scalars, fixed-point math, quantization, byte order, POD traits | CNL |
| `Cbl/Core/Time` | Tick configuration, rational delta, closed-form step schedule | `Math` |
| `Cbl/Core/Physics` | Canonical state, working state, integrators, energy ledger | `Math`, `Time` |
| `Cbl/Core/Contacts` | Contact keys, budget, support, load and CoP, cone, slide, peer coupling | `Math`, `Physics` |
| `Cbl/Core/Drive` | Bank, directive, resolved row, curve, plant, transition brake, cone result, work rows, and the authoritative step | `Math`, `Physics`, `Contacts`, `Time` |
| `Cbl/Core/Locomotion` | Input merge, intent, authority, facing, and the accounted turn channel | `Math`, `Physics`, `Contacts`, `Time` |
| `Cbl/Core/Data` | Bank bake, read, validate, hash | `Drive` |
| `Cbl/Core/Replay` | State and frame serialization, hashing | `Physics`, `Drive` |
| `Cbl/Ecs` | Component and system contracts | `Drive`, `Locomotion` |
| `Cbl/Coupling` | Contract, plan slot, directive commit, prediction, correction, ledgers | `Math` |
| `Cbl/Animation/Pcmf` | Field, pattern, phase, contact plan, pose, force feedback, proposed directive | `Coupling` |
| `Cbl/Abi` | Stable C ABI | All kernel modules |

The dependency graph is a DAG. `Cbl/Core` never includes `Cbl/Coupling` or `Cbl/Animation`. `Cbl/Coupling` includes
`Cbl/Math`, not `Cbl/Core`. The animation includes the coupling. The C ABI wraps the kernel and does not expose the
PCMF.

## 2. Tick files

```text
Input          Cbl/Core/Locomotion/InputMerge.*, Intent.h
Directive      Cbl/Coupling/Contract.h, Cbl/Core/Drive/Directive.h
Contact        Cbl/Core/Contacts/Budget.*, Support.*, Equilibrium.*
Resolve        Cbl/Core/Drive/Bank.*, ResolvedRow.*, Curve.*
Plants         Cbl/Core/Drive/Plant.*
Brake          Cbl/Core/Drive/TransitionBrake.*
Drive          Cbl/Core/Drive/Resolve.*
Cone           Cbl/Core/Contacts/Cone.*
Gravity        Cbl/Core/Drive/Resolve.*
Forced         Cbl/Core/Drive/Step.* (a resolved per-tick external impulse)
Integrate      Cbl/Core/Physics/FixedIntegrator.*
Slide          Cbl/Core/Contacts/Slide.*
Facing         Cbl/Core/Locomotion/Facing.*
Write          Cbl/Core/Physics/StateOps.*, Cbl/Core/Replay/StateHash.*
```

The exact file names follow the module split; a file is not a contract. The contract is the type and the order in
[Drive model](../Architecture/DriveModel.md) and [Frame pipeline](../Architecture/FramePipeline.md).

## 3. Rules

- No heap allocation, no exceptions, no RTTI, and no `std::function` in the tick path.
- No hidden global state. The only persistent state is the canonical state, the working state, the plant set, the
  drive memory (previous intent), the facing state, and the ledgers. Replay restores all of them.
- Every cross-layer block is a fixed-capacity POD with explicit padding and a byte-wise hash.
- No name, text, asset path, bone, or clip id enters the kernel. Numeric animation and part ids only.
- The kernel links CNL and xxHash and nothing engine-specific.
- A public header compiles on its own; a module includes only what it uses.
- The fixed-point path is authoritative. A float helper is a boundary conversion or a display/diagnostic path, never a
  body writer.

## 4. State ownership

| State | Owner | Restored by |
|---|---|---|
| `CanonicalState` | Kernel | Snapshot/replay |
| `WorkingState` / `FixedWorkingState` | Kernel | Snapshot/replay |
| `Drive::PlantSet` | Kernel | Replay bundle |
| `Drive::DriveMemory` | Kernel | Replay bundle |
| `Locomotion::FacingState` | Kernel | Replay bundle |
| `Drive::EnergyLedger`, angular ledger | Kernel | Replay bundle |
| `DriveDirective` (committed) | Coupling | Directive slot/replay |
| `MotionReport`, pose | Animation | Replay bundle |
| `DisplayRootResidual` | Display stage | Replay bundle |

A state that is not in this table and not derived from one of these entries is a bug.

## 5. Build targets

| Target | Content |
|---|---|
| `CBLKernel` | `Cbl/Core`, `Cbl/Math`, `Cbl/Ecs`, `Cbl/Abi` |
| `CBLCoupling` | `Cbl/Coupling` |
| `CBLPcmf` | `Cbl/Animation/Pcmf` |
| `CBLTests` | Unit, conformance, and acceptance tests |
| `CBLBench` | Kernel and contact benchmarks |

The kernel target does not link the coupling or the animation. A host links the layers it uses.

## 6. Removed modules

The rewrite removes the tier ladder, the absorption channel, the old drive profile, and the stance-only binding view.
The replacement is the per-animation bank, the directive, the resolved row, the signed curve, and the body-level
transition brake. A compatibility shim is not part of the architecture.

## Related documents

- [Overview](../Architecture/Overview.md): the layer contract.
- [Drive model](../Architecture/DriveModel.md): the channel order.
- [Numeric model](NumericModel.md): the quanta and the ledger.
- [Motion contract](../Architecture/Contract.md): the cross-layer blocks.
- [C ABI](CAbi.md): the stable C surface.
