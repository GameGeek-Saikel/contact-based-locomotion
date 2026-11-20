# Contact-Based Locomotion (CBL)

<p align="center">
  <img src="Docs/Assets/debug-view.png" alt="CBL reference demo" width="100%"/>
</p>

CBL is an engine-agnostic locomotion kernel whose **horizontal body displacement and contact support are fully physical**: every meter of horizontal movement comes from a deterministic contact-impulse solve. The animation layer supplies pose, support phase, and contact geometry; it never writes horizontal displacement. A typed coupling layer keeps ownership, timing, and error accounting explicit.

The reference demo is not fully physical in every axis yet. Vertical terrain height is a host containment/ground-follow path, facing is host/animation-owned, and the borrowed Motion Matching animation stack does not meet the five owner requirements (data efficiency, 100-character performance, force feedback, physics-authoritative trajectory, terrain response). The independent review and conditional PCMF approval are in [Animation system review](Docs/Architecture/AnimationSystemReview.md); full physical height and animation remain targets.

The reference demo uses Motion Matching, foot lock, and display grounding so that the kernel can be played and tested. Those components are **borrowed** to complete the demo and are not the project's technical route. See [Borrowed components](Docs/Reference/BorrowedComponents.md).

## Positioning

| Question | CBL's answer | Status |
|---|---|---|
| Where does body movement come from? | Horizontal contact impulses after authority, contact budget, friction cone, power budget, and collision. No root motion, input integration, or scripted translation writes the horizontal canonical state. | Implemented for horizontal/contact; vertical height is host ground-follow |
| How does a designer build a movement technique? | As a contact program: locomotion pattern, turn curve, impulse profile, per-limb force site, surface response. The solver produces the motion; balance is explicit and testable. | Partially implemented |
| Does it only work for humanoids? | The contract has eight per-limb channels; a six-leg stance uses the same budget, support, solve, and coupling path. Gait is data, not a species branch. | Kernel boundary implemented |
| What about the one-tick delay? | Target: predict the current tick's report from the last actual report and correct against the actual report in the same frame. The reference pipeline still uses a one-tick latch. | Target design |
| What about the animation stack? | Motion Matching and foot lock are a borrowed baseline. It does not meet the five owner requirements; the target is a compact physics-coupled motion field (PCMF) with a contact-constrained solve. | Borrowed baseline; not approved; PCMF conditionally approved for a prototype |
| Why not a learned model? | The displacement layer has no network, training data, or inference. Cost is fixed per tick and scales with contacts, not with a model or database. | Measured for the kernel |
| What about 100-character performance? | The animation-owned cost is about 24 us/character flat and 69-82 us/character course; 100 characters are 2.4-8.2 ms, over the 1.5 ms animation target. The kernel is separate. | Not met; conditional PCMF target |

The full claim boundary is in [Positioning](Docs/Architecture/Positioning.md). The short version: CBL claims the displacement kernel, the coupling contract, the morphology-neutral channel model, and the performance/verification of that core. It does not claim Motion Matching, inertialization, foot IK, foot lock, ground rebase, capsule movement, or the animation assets.

## What is implemented

- Deterministic kernel: 48-byte quantized canonical state, 60 Hz fixed tick, authority arbitration, contact budget, friction cones, energy projection, support constraint, collide-and-slide, replay hashing, and a stable C ABI.
- Contract: fixed-capacity `MotionQuery`, `MotionReport`, and `MotionLedger`; one-tick latch; authority modes; residual ledger.
- Morphology-neutral coupling: eight per-limb channels; a six-leg slice through the same budget, solve, and latch.
- Reference demo in three modes: fused (default), animation, and physics. The fused mode makes the kernel the only writer of horizontal body position; vertical height is a host ground-follow path.
- C++20, CMake 3.24 or newer, OpenGL 3.3, and a C ABI for C#, GDScript, Rust, and engine plugins.

Known limitations: the demo's per-leg force cut, governor, and dedicated slip probes use the absolute contact-to-anchor distance, including the 2 cm one-tick versus slow 5 cm cases; display grounding and the camera-turn/start/turn motion-quality probes still use sole-speed diagnostics. See [Foot slip metric](Docs/Architecture/SlipMetric.md). The borrowed animation stack is not approved against the five owner requirements; its animation-owned cost is about 24 us/character flat and 69-82 us/character course, and 100 characters are 2.4-8.2 ms, over the 1.5 ms animation target. Vertical terrain height is a host ground-follow path. See [Animation system review](Docs/Architecture/AnimationSystemReview.md).

## Demo stack: borrowed

| Component | Role in the demo | Claimed? |
|---|---|---|
| Motion Matching runtime | Pose selection, search, transitions | No |
| Inertialization | Transition continuity | No |
| Capsule controller primitives | Sweep, slope, step, snap-to-ground | No |
| Foot lock, foot IK, ground rebase | Keep the display pose on the surface | No |
| Universal Animation Library assets | Character and clips | No |

The kernel can be hosted with a different animation stack. If replacing the animation layer breaks a kernel test, the boundary is wrong.

## Architecture

| Layer | Responsibility | Code | Status |
|---|---|---|---|
| Physics kernel | Canonical state, authority, contact budget, friction, impulses, energy, collide-and-slide | `Cbl/` | CBL contribution |
| Animation | Motion Matching or another pose source, foot lock, grounding | `Animation/`; demo adapter in `Demo/Animation` | Borrowed baseline; not approved against the five requirements |
| Coupling and bridge | `MotionQuery` / `MotionReport` / `MotionLedger`, fixed tick, latch or prediction, residual ledger | `Cbl/Core/Coupling` and `Bridge/` | CBL contribution |

For the design, start with [Docs/Architecture/Overview.md](Docs/Architecture/Overview.md). The claim boundary, the target designs, and the animation review are in [Positioning](Docs/Architecture/Positioning.md), [Latency](Docs/Architecture/Latency.md), [Motion adaptation](Docs/Architecture/MotionAdaptation.md), and [Animation system review](Docs/Architecture/AnimationSystemReview.md). The normative long form is the LaTeX paper in [Docs/Paper/](Docs/Paper/README.md).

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
| `Animation/` | Engine-agnostic animation runtime (borrowed baseline) |
| `Bridge/` | `MotionReport` to `AnimGaitState` coupling bridge |
| `Demo/` | Reference host: shared kit, animation adapter, and three demo modes |
| `Test/` | Kernel, acceptance, host, and framework tests |
| `Benchmarks/` | Kernel and animation micro-benchmarks |
| `Docs/` | Architecture, implementation, testing, research, reference, animation production, and paper |
| `Build/` | CMake modules, batch scripts, and generated output |

## Testing

```cmd
Build\cbl.bat -Task test       rem 64 CTest entries, 612 GoogleTest cases
Build\cbl.bat -Task gate       rem clang-cl strict warnings
Build\cbl.bat -Task format     rem clang-format 23.1.2 baseline
Build\cbl.bat -Task lint       rem source-pattern scan
```

CTest registers one entry per test target. The 64 entries cover the kernel, acceptance, animation, physics, demo probes, and benchmarks; the six GoogleTest binaries contain 612 cases. For the target list, probe matrix, and acceptance evidence, see [Docs/Testing/README.md](Docs/Testing/README.md).

## Documentation

| Topic | Document |
|---|---|
| Documentation index | [Docs/README.md](Docs/README.md) |
| Positioning and claim boundary | [Docs/Architecture/Positioning.md](Docs/Architecture/Positioning.md) |
| Architecture overview | [Docs/Architecture/Overview.md](Docs/Architecture/Overview.md) |
| Latency target | [Docs/Architecture/Latency.md](Docs/Architecture/Latency.md) |
| Motion adaptation target | [Docs/Architecture/MotionAdaptation.md](Docs/Architecture/MotionAdaptation.md) |
| Animation system review | [Docs/Architecture/AnimationSystemReview.md](Docs/Architecture/AnimationSystemReview.md) |
| Foot slip metric | [Docs/Architecture/SlipMetric.md](Docs/Architecture/SlipMetric.md) |
| Borrowed components | [Docs/Reference/BorrowedComponents.md](Docs/Reference/BorrowedComponents.md) |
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
