# Implementation

Build, test, and integration entry points for the repository, and how this folder relates to the architecture and
reference pages.

## What this folder is for

| Folder | Answers |
|---|---|
| [Architecture](../Architecture/README.md) | Which layer owns which quantity, the drive, the tick order |
| [Reference](../Reference/LocomotionProfile.md) | The normative surfaces: locomotion profile, project config, bank, numeric model, host integration |
| Implementation, this folder | How to build, test, and run the host that carries the architecture |

An architecture page states a contract; a page here states how the code and a run observe it.

## Build

`Build\cbl.bat` is the single developer entry point; `Build/README.md` documents the scripts beneath it.

```bat
Build\cbl.bat -Task all
Build\cbl.bat -Task gate
Build\cbl.bat -Task format -Fix
Build\cbl.bat -Task lint
Build\cbl.bat -Task artifacts
Build\cbl.bat -Task run -Mode fused
Build\cbl.bat -Task run -Mode physics --terrain stairs
Build\cbl.bat -Task run -Mode animation
```

| Task | Action |
|---|---|
| `configure` | Configure CMake |
| `build` | Build the configured preset |
| `test` | Run CTest |
| `all` | Configure, build, and test |
| `gate` | clang-cl strict-warning build and tests |
| `format` | Check clang-format; `-Fix` rewrites files |
| `lint` | Scan source patterns |
| `artifacts` | Reject tracked build outputs |
| `anim` | Run headless demo probes and a screenshot check |
| `run` | Build, then start `CBLDemo` |
| `clean` | Remove `Build/out` |

`-Preset dev|debug|release` selects the CMake preset, `-Mode fused|animation|physics` selects the demo layer, and
`-Headless` runs without a window. `cmake --preset dev`, `cmake --build --preset dev`, and `ctest --preset dev` do the
same three steps directly. Output goes to `Build/out/<preset>`; the first configure fetches the pinned dependencies
and needs network access.

`CBL_BUILD_TESTS`, `CBL_BUILD_DEMO`, `CBL_BUILD_PCMF`, and `CBL_INSTALL` gate the entry points on this page; the gate
definitions and sanitizer runs are in [Build gates](../Reference/BuildGates.md).

## Test

`Build\cbl.bat -Task test` runs the suite. CTest registers one entry per test target; set `CBL_GTEST_PER_CASE=ON` to
register one per case. The labels, probes, and per-suite coverage are in [Testing](../Testing/README.md). The drive
gates are in `CBLConformanceTests`; the bank, directive, row resolution, plant, curve, transition brake, and energy
ledger are in `CBLDriveTests`.

## Integration

| Entry point | Use |
|---|---|
| `find_package(CBL)` | CMake package exporting `CBL::Kernel`, `CBL::KernelSettings`, `CBL::Coupling`, and `CBL::Pcmf` with `CBL_INSTALL=ON` and the target built |
| C ABI | `cbl_*` calls declared in `Cbl/Abi/CblAbi.h`, including the bank, directive, plant set, and drive step; see [C ABI](../Reference/CAbi.md) |
| Motion contract | The types in `Cbl/Coupling/Contract.h`: `DriveDirective`, `ResolvedRow`, `PlantSet`, `MotionQuery`, `MotionReport`; see [Motion contract](../Architecture/Contract.md) |
| Host adapters | Probe, snapshot, support, and sweep code in `Demo/Reference/Host`; duties in [Host integration](../Reference/HostIntegration.md) |

A host supplies geometry, input, contact evidence, and the proposed directive; it writes no body state. The reference
demo is the only host in the tree.

## Pages in this folder

| Page | Contents |
|---|---|
| [PCMF layer](PcmfLayer.md) | Query inputs, field, pattern and plan, solve, force feedback, report, proposed directive |
| [PCMF preview](PcmfPreview.md) | The PCMF-only layer: what it shows, its fixed panel, manual input, top-k pose matching |
| [Demo](Demo.md) | Run, controls, HUD, flags, parameters, the UAL character |
| [Debug UI](DebugUi.md) | Showcase HUD, drive readouts, shortcuts, and readout meaning |
| [Demo architecture](DemoArchitecture.md) | Layers, one tick, host wiring, log self-check, source layout |
