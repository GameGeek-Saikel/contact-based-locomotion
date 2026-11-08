# Contact-Based Locomotion (CBL)

<p align="center">
  <img src="Docs/Assets/debug-view.png" alt="CBL test scene" width="100%"/>
</p>

CBL is an engine-agnostic locomotion system for 3D games. It combines a deterministic contact/impulse kernel, a Motion Matching animation runtime, and a typed coupling layer. The kernel owns body displacement; the animation runtime owns pose selection, foot contact, and ground adaptation; the coupling layer defines ownership, timing, and error accounting between the two.

The project targets responsive character movement on slopes, stairs, and uneven terrain while keeping replay, rollback, and host integration deterministic.

## Design

| Layer | Responsibility | Code |
|---|---|---|
| Kernel | Canonical state, authority, contact budget, friction, impulses, collide-and-slide | `Cbl/` |
| Animation runtime | Motion Matching, inertialization, root motion, foot lock, ground rebase | `Animation/`; Demo adapter in `Demo/Animation` |
| Coupling | `MotionQuery` / `MotionReport` / `MotionLedger`, fixed tick, 1-tick latch | `Cbl/Core/Coupling` seed |

The kernel provides a 48-byte quantized state, fixed-rate scheduling, contact budgets with friction cones, energy projection, replay hashing, a C ABI, and an LDF data format. The animation runtime is built around a 57-feature (39 base + 18 environment) Motion Matching database, deterministic AABB search, inertialized transitions, two-bone foot locking, and an embed-then-lift ground rebase. Run the reference host with `--mm`. The coupling layer is specified as a contract, a scheduler, and a ledger.

## Kernel features

- Deterministic contact/impulse kernel with fixed 60 Hz physics and integer tick scheduling.
- Authority grants with priority arbitration and per-channel gating.
- Contact budgets: normal load with slope cosine, friction cones, anisotropic friction, attraction contacts.
- Collide-and-slide with step handling, teleport events, and support frames.
- Energy budget projection with braking priority.
- Replay frames, state hashing, rollback, golden vectors, and tick-rate matrix tests.
- Stable C ABI for C#, GDScript, Rust, and engine plugins.
- LDF schema for locomotion patterns, turn curves, impulse profiles, and media.

## Animation runtime design

- 57-feature Motion Matching database with AABB search and inertialized transitions.
- Environment features: 2D footprint ellipses, obstacle penalties, height cues.
- Long-horizon query over 20/40/60-frame future intervals.
- Learned Motion Matching compression with projector, stepper, and decompressor networks.
- Two-bone foot lock with world anchors and release rules.
- Embed-then-lift ground rebase for slopes, stairs, and moving platforms.
- Root-motion extraction and 1-tick report to the coupling layer.
- Run: the UAL eight-way Jog loops are manually bound and Shift uses the continuous eight-way blend; Run/Jog start/stop clips play when present, otherwise the loop uses an acceleration ramp. Sprint animations are removed from Animation Lab (source GLBs are kept). Under RM the run gaits fall back to input-driven motion while Walk/Turn keep root motion.

## Coupling design

- Typed downlink query and uplink report with fixed capacity and quantized fields.
- 1-tick latch, authority modes, residual ledger, and fallback paths.
- Height request and pose adjustment split across body and pose spaces.

## Status

| Area | State |
|---|---|
| Kernel M0 | Complete; test suite and exit gate pass |
| Kernel M1 host backend | Implemented in `Cbl/Host/Backend` |
| Animation sampler | Implemented in `Demo/Animation/AnimationPlayer`; accepts external runtime poses |
| Animation runtime | `Animation/` implemented: 57-feature MM, AABB, inertialization, foot lock, ground rebase, root ledger; `--mm` demo integration |
| Coupling contract | Design complete; `AnimGaitState` + 1-tick latch seed implemented |

## Platforms

| Platform | Verification |
|---|---|
| Windows x64 | MSVC; demo and kernel tests |
| Linux x64 | CI; GCC kernel tests |
| macOS | CI; clang kernel tests |

## Requirements

| Requirement | Version |
|---|---|
| CMake | 3.24 or newer |
| C++ | C++20; MSVC 19.51+ verified on Windows |
| Ninja | Optional; used by presets |
| GPU | OpenGL 3.3 core |
| Git LFS | Required to clone the `Demo/Assets` GLB files (install once with `git lfs install`) |
| Network | Required for the first configure (SDL3, glm, cgltf, stb, ImGui, GoogleTest, CNL, xxHash, glad) |

## Build

Clone with Git LFS available; if `Demo/Assets/*.glb` came down as pointer text, run `git lfs pull`.

Windows:

~~~cmd
Build\cbl.bat -Task all
~~~

`Build\cbl.bat` 是统一入口：`-Task build|test|gate|format|lint|run`。Windows 侧的入口全部是
批处理，不经过 PowerShell 执行策略，双击或任意 shell 调用都能跑；源码模式扫描的规则实现是
跨平台的 Python（`SourcePatterns` 在 Linux/macOS CI 上也跑它）。细节见 `Build/README.md`。

Manual CMake (presets live in Build/):

~~~bash
cd Build
cmake --preset dev
cmake --build --preset dev
ctest --preset dev
~~~

## Run the demo

Double-click `Build\run-demo.bat` for a menu, or pick a mode directly:

~~~cmd
Build\run-demo.bat                            # menu: integrated / animation / physics / check
Build\run-demo.bat -Mode animation            # animation only
Build\run-demo.bat -Mode physics              # physics only (window)
Build\run-demo.bat -Mode physics -Headless --frames 600 --hash-every 60
Build\run-demo.bat -Check            # 7 probes + screenshot, no window
~~~

| Mode | What runs | Doc |
|---|---|---|
| `integrated` | Kernel character + Motion Matching + coupling bridge | [Demo.md](Docs/Implementation/Demo.md) |
| `animation` | UAL1/UAL2 Motion Matching, foot lock, ground rebase | [AnimationLab.md](Docs/Testing/AnimationLab.md) |
| `physics` | Capsule proxy, contact solve; `--headless` prints `StateHash` | [PhysicsLab.md](Docs/Testing/PhysicsLab.md) |

Scripted use: `Build\cbl.bat -Task run -Mode animation`.

## Integration

| Consumer | Entry point |
|---|---|
| C++ host | `#include <Cbl/Cbl.h>` |
| C ABI host | `#include <Cbl/Abi/CblAbi.h>` |
| Engine host | [Docs/HostIntegration.md](Docs/HostIntegration.md) |

## Documentation

| Topic | Document |
|---|---|
| Architecture overview | [Docs/Architecture/Overview.md](Docs/Architecture/Overview.md) |
| Kernel | [Docs/Architecture/Kernel.md](Docs/Architecture/Kernel.md) |
| Kernel specification | [CBL架构实现规范.md](CBL架构实现规范.md) |
| Animation runtime | [Docs/Architecture/Animation.md](Docs/Architecture/Animation.md) |
| Animation implementation | [Docs/Implementation/AnimationRuntime.md](Docs/Implementation/AnimationRuntime.md) |
| Coupling | [Docs/Architecture/Coupling.md](Docs/Architecture/Coupling.md) |
| Frame pipeline | [Docs/Architecture/FramePipeline.md](Docs/Architecture/FramePipeline.md) |
| Host integration | [Docs/HostIntegration.md](Docs/HostIntegration.md) |
| C ABI | [Docs/CAbi.md](Docs/CAbi.md) |
| Testing | [Docs/Testing.md](Docs/Testing.md) |
| Research and evidence | [Docs/Research/README.md](Docs/Research/README.md) |
| Kernel math audit | [Docs/Research/kernel-math-audit.md](Docs/Research/kernel-math-audit.md) |
| Animation scenarios and bugs | [Docs/Research/animation-industry-bugs.md](Docs/Research/animation-industry-bugs.md) |
| Roadmap | [Docs/Roadmap.md](Docs/Roadmap.md) |

Full documentation index: [Docs/README.md](Docs/README.md).

## Repository layout

| Path | Content |
|---|---|
| `Cbl/` | Engine-agnostic kernel library; installed target |
| `Animation/` | Engine-agnostic animation runtime: database, search, pose, foot lock, ground rebase |
| `Bridge/` | MotionReport → AnimGaitState coupling bridge |
| `Cbl/Core/Contacts` | Snapshots, probes, support, budgets, solving, slide |
| `Cbl/Core/Locomotion` | Authority, input merge, intent, impulse profiles |
| `Cbl/Core/Physics` | State, working state, medium, energy, integrators |
| `Cbl/Core/Coupling` | Gait state, latch, pose-offset ledger |
| `Cbl/Math` | Quanta, quantisation, fixed-point arithmetic |
| `Cbl/Abi` | Stable C ABI facade |
| `Demo/` | Reference host: `Kit/` (shared window/render/scene, `CBLDemoKit`), `Animation/` + `Asset/` (host glue), `App/{Integrated,AnimationLab,PhysicsLab}` |
| `Test/` | Kernel, acceptance, host, and framework tests |
| `Benchmarks/` | Kernel micro-benchmarks |
| `Docs/` | Documentation |
| `Build/` | Build system support: CMake modules, build/run/format/lint scripts, generated `out/` |

## Testing

~~~cmd
Build\cbl.bat -Task test
~~~

Suite list, acceptance matrix, and measured results: [Docs/Testing.md](Docs/Testing.md).

## License

[MIT](./LICENSE) © 2026 Saikel-Orado-Liu aka GameGeek-Saikel
