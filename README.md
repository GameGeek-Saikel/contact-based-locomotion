# Contact-Based Locomotion (CBL)

<p align="center">
  <img src="Docs/Assets/debug-view.png" alt="CBL reference demo" width="100%"/>
</p>

CBL is an engine-agnostic locomotion system for 3D games. It combines a deterministic contact and impulse kernel, a Motion Matching animation runtime, and a typed coupling layer. The kernel owns body displacement. The animation runtime owns pose selection, foot contact, and ground adaptation. The coupling layer defines ownership, timing, and error accounting between them.

The result is responsive movement on slopes, stairs, and uneven terrain that remains replayable and testable. A swing foot never propels the body. A support foot contributes force only after the animation marks it as planted and the kernel confirms contact.

## Highlights

- Deterministic kernel with a 48-byte quantized canonical state, a 60 Hz fixed tick, authority arbitration, contact budgets, friction cones, energy projection, replay hashing, and a stable C ABI.
- Motion Matching runtime with 57 features (39 base and 18 environment), a two-level AABB search, inertialized transitions, two-bone foot lock, and embed-then-lift ground rebase.
- Coupling contract with fixed-capacity `MotionQuery`, `MotionReport`, and `MotionLedger` messages, a one-tick latch, authority modes, and a residual ledger.
- Reference demo in three modes: fused (default), animation, and physics. The fused mode makes the kernel the only writer of body position.
- C++20, CMake 3.24 or newer, OpenGL 3.3, and a C ABI for C#, GDScript, Rust, and engine plugins.

## Architecture

| Layer | Responsibility | Code |
|---|---|---|
| Kernel | Canonical state, authority, contact budget, friction, impulses, collide-and-slide | `Cbl/` |
| Animation runtime | Motion Matching, inertialization, root motion, foot lock, ground rebase | `Animation/`; demo adapter in `Demo/Animation` |
| Coupling | `MotionQuery` / `MotionReport` / `MotionLedger`, fixed tick, one-tick latch | `Cbl/Core/Coupling` and `Bridge/` |
| Fused demo | Contact-gated displacement, terrain friction, per-foot probes, slip gate | `Demo/App/AnimationLab/Lab/LabKernel.*` |

For the full design, start with [Docs/Architecture/Overview.md](Docs/Architecture/Overview.md). The normative kernel model is the LaTeX paper in [Docs/Paper/](Docs/Paper/README.md).

## Requirements

| Requirement | Version |
|---|---|
| CMake | 3.24 or newer |
| C++ | C++20; MSVC 19.51 or newer on Windows |
| Ninja | Optional; used by the presets |
| GPU | OpenGL 3.3 core |
| Git LFS | Required for the GLB assets under `Demo/Assets` |
| Network | First configure only, to fetch SDL3, glm, cgltf, stb, Dear ImGui, glad, GoogleTest, CNL, and xxHash |

## Build

```cmd
git lfs install
git lfs pull
Build\cbl.bat -Task all
```

`Build\cbl.bat` is the supported Windows entry point. Tasks: `configure`, `build`, `test`, `all`, `gate`, `format`, `lint`, `artifacts`, `anim`, `clean`, and `run`. The scripts under `Build/` are plain batch files and do not require PowerShell.

Manual CMake, from the repository root:

```bash
cmake --preset dev
cmake --build --preset dev
ctest --preset dev
```

## Run the demo

```cmd
Build\run-demo.bat                          rem menu
Build\run-demo.bat -Mode animation          rem animation subset
Build\run-demo.bat -Mode physics            rem physics subset
Build\run-demo.bat -Check                   rem probes and screenshot
Build\cbl.bat -Task run -Mode animation     rem scripted launch
```

| Mode | What runs | Documentation |
|---|---|---|
| fused (default) | Animation Lab, Motion Matching, and the CBL kernel: contact gating, material friction, foot-slip gate | [Demo](Docs/Implementation/Demo.md), [Demo architecture](Docs/Implementation/DemoArchitecture.md) |
| `animation` | Animation subset: UAL1 and UAL2 Motion Matching, foot lock, ground rebase, input-driven movement | [Animation Lab](Docs/Testing/AnimationLab.md) |
| `physics` | Physics subset: capsule proxy and contact solve; `--headless` prints state hashes | [Physics Lab](Docs/Testing/PhysicsLab.md) |

The debug panel opens by default. It starts in English and switches to Chinese with `F3` or `--debug-language zh`. `F1` hides the panel, `F2` collapses it, and `Ctrl+Q` quits. See [Debug UI](Docs/Implementation/DebugUi.md).

## Integration

| Consumer | Entry point |
|---|---|
| C++ host | `#include <Cbl/Cbl.h>` |
| C ABI host | `#include <Cbl/Abi/CblAbi.h>` |
| Engine host | [Host integration](Docs/Reference/HostIntegration.md) |

## Repository layout

| Path | Content |
|---|---|
| `Cbl/` | Engine-agnostic kernel library; the installed target |
| `Animation/` | Engine-agnostic animation runtime |
| `Bridge/` | `MotionReport` to `AnimGaitState` coupling bridge |
| `Demo/` | Reference host: shared kit, animation adapter, and three demo modes |
| `Test/` | Kernel, acceptance, host, and framework tests |
| `Benchmarks/` | Kernel and animation micro-benchmarks |
| `Docs/` | Architecture, implementation, testing, research, reference, animation production, and paper |
| `Build/` | CMake modules, batch scripts, and generated output |

## Testing

```cmd
Build\cbl.bat -Task test       rem 64 CTest entries, 602 GoogleTest cases
Build\cbl.bat -Task gate       rem clang-cl strict warnings
Build\cbl.bat -Task format     rem clang-format 23.1.2 baseline
Build\cbl.bat -Task lint       rem source-pattern scan
```

CTest registers one entry per test target. The 64 entries cover the kernel, acceptance, animation, physics, demo probes, and benchmarks; the six GoogleTest binaries contain 602 cases. For the target list, probe matrix, and acceptance evidence, see [Docs/Testing/README.md](Docs/Testing/README.md).

## Documentation

| Topic | Document |
|---|---|
| Documentation index | [Docs/README.md](Docs/README.md) |
| Architecture overview | [Docs/Architecture/Overview.md](Docs/Architecture/Overview.md) |
| Architecture paper | [Docs/Paper/README.md](Docs/Paper/README.md) |
| Animation runtime | [Docs/Architecture/Animation.md](Docs/Architecture/Animation.md) |
| Coupling | [Docs/Architecture/Coupling.md](Docs/Architecture/Coupling.md) |
| Frame pipeline | [Docs/Architecture/FramePipeline.md](Docs/Architecture/FramePipeline.md) |
| Host integration | [Docs/Reference/HostIntegration.md](Docs/Reference/HostIntegration.md) |
| C ABI | [Docs/Reference/CAbi.md](Docs/Reference/CAbi.md) |
| Testing | [Docs/Testing/README.md](Docs/Testing/README.md) |
| Research | [Docs/Research/README.md](Docs/Research/README.md) |

## License

[MIT](LICENSE) © 2026 Saikel-Orado-Liu aka GameGeek-Saikel
