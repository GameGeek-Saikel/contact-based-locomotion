# Implementation

Build, test, and integration documentation for CBL.

## Build

The repository uses one developer entry point:

```bat
Build\cbl.bat -Task all
Build\cbl.bat -Task gate
Build\cbl.bat -Task format -Fix
Build\cbl.bat -Task lint
Build\cbl.bat -Task run
Build\cbl.bat -Task run -Mode animation
Build\cbl.bat -Task run -Mode pcmf
Build\cbl.bat -Task run -Mode physics --scenario walk
```

`cbl.bat` only dispatches. The build logic lives in `Build\build.bat` and
`Build\build-clang.bat`; the demo launcher lives in `Build\run-demo.bat`.
Toolchain discovery, non-interactive Git, and the network preflight are shared in
`Build\lib\CblToolchain.bat`.

| Task | Action |
|---|---|
| `configure` | Configure CMake |
| `build` | Build the configured preset |
| `test` | Run CTest |
| `all` | Configure, build, and test |
| `gate` | clang-cl strict-warning gate |
| `format` | Check clang-format; add `-Fix` to rewrite files |
| `lint` | Scan source patterns |
| `artifacts` | Reject tracked build outputs |
| `anim` | Run headless demo probes and a screenshot check |
| `run` | Build, then start `CBLDemo` |
| `clean` | Remove `Build/out` |

`-Preset dev|debug|release` selects the CMake preset. `-Mode fused|animation|pcmf|physics`
selects the demo mode; `fused` is the default. `-Detached` starts the demo in a
separate process. `-SshGit` configures dependencies through SSH when HTTPS to
GitHub is not available.

CMake presets live at the repository root:

```bash
cmake --preset dev
cmake --build --preset dev
ctest --preset dev
```

Outputs go to `Build/out/<preset>`. The first configure needs network access and
Python 3; the demo generates its glad loader at configure time.

## CMake options

| Option | Default | Effect |
|---|---|---|
| `CBL_WARNINGS_AS_ERRORS` | `ON` | Treat compiler warnings as errors |
| `CBL_DISABLE_EXCEPTIONS` | `ON` | Disable C++ exceptions in library targets |
| `CBL_DISABLE_RTTI` | `ON` | Disable RTTI in the kernel target |
| `CBL_STRICT_FP` | `ON` | Disable FMA contraction and fast math in the kernel target |
| `CBL_BUILD_TESTS` | `ON` | Build tests |
| `CBL_GTEST_PER_CASE` | `OFF` | Register each GoogleTest case as a separate CTest entry |
| `CBL_BUILD_KERNEL` | `ON` | Build `CBLKernel` |
| `CBL_BUILD_ANIMATION` | `ON` | Build the borrowed engine-independent `CBLAnimation` runtime |
| `CBL_BUILD_PCMF` | `ON` | Build the PCMF animation layer in `Cbl/Animation/Pcmf` and its demo preview |
| `CBL_BUILD_DEMO` | `ON` | Build `CBLDemo`; requires the kernel and animation targets |
| `CBL_BUILD_PHYSICS_LAB` | `ON` | Build `CBL::PhysicsLabCore` |
| `CBL_BUILD_BENCH` | `OFF` | Build micro-benchmarks |
| `CBL_CHECK_HEADER_SELF_CONTAINMENT` | `OFF` (`ON` in presets) | Compile each public header in isolation |
| `CBL_INSTALL` | `ON` | Export the CMake package |

## Documentation

| Document | Contents |
|---|---|
| [PCMF layer](PcmfLayer.md) | Prototype modules, field, phase, planner, solve, force feedback, tests |
| [PCMF preview](PcmfPreview.md) | `--mode pcmf`, minimal PCML loop, HUD, commands |
| [Animation runtime](AnimationRuntime.md) | Database, search, pose pipeline, root motion, foot lock, grounding, demo integration, replay |
| [Demo](Demo.md) | Run the demo, controls, command-line options, scenes |
| [Demo architecture](DemoArchitecture.md) | Modes, fused tick order, displacement layer, source layout |
| [Debug UI](DebugUi.md) | Debug panel pages, shortcuts, per-leg tuning, profiling, physics readouts |
| [Testing](../Testing/README.md) | Test targets and commands |
| [Animation Lab](../Testing/AnimationLab.md) | Animation subset and Motion Matching probes |
| [Physics Lab](../Testing/PhysicsLab.md) | Headless physics commands and StateHash |
| [Build gates](../Reference/BuildGates.md) | Compiler, format, source-pattern, and sanitizer gates |
| [Host integration](../Reference/HostIntegration.md) | Host deliverables and integration steps |
| [C ABI](../Reference/CAbi.md) | C binary interface |
| [ECS contract](../Reference/EcsContract.md) | Component and system contracts |
| [LDF schema](../Reference/LdfSchema.md) | Locomotion description fields |
| [Dependencies](../Reference/Dependencies.md) | Third-party allowlist |
| [Numeric model](../Reference/NumericModel.md) | Quantization and fixed-point model |
| [Performance budget](../Reference/PerformanceBudget.md) | Runtime budgets |
| [Architecture overview](../Architecture/Overview.md) | Layer responsibilities and tick data flow |
