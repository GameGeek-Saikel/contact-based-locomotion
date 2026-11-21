# Contact-Based Locomotion (CBL)

<p align="center">
  <img src="Docs/Assets/showcase-fused.png" alt="CBL reference demo" width="100%"/>
</p>

CBL is an engine-agnostic locomotion architecture with two contributions: a deterministic contact-impulse kernel that owns horizontal/contact body state, and a physics-coupled motion field (PCMF) for animation. Vertical height, facing, and collision are accounted kinematic channels with explicit budgets. The PCMF writes pose, a phase/contact-plan proposal, anchors, and a report; it never writes body state. A typed coupling layer keeps ownership, tick order, prediction, and error accounting explicit.

The reference demo uses Motion Matching, foot lock, and display grounding so that the kernel can be played and tested. Those components are **borrowed** to complete the demo and are not the target animation architecture. See [Borrowed components](Docs/Reference/BorrowedComponents.md).

## Positioning

| Question | CBL's answer | Status |
|---|---|---|
| Where does body movement come from? | Horizontal/contact movement comes from contact impulses after authority, contact budget, friction cone, power budget, and collision. The kernel also owns accounted height/facing/collision channels; no root motion, input integration, or scripted translation writes body state. | Kernel core implemented; height/facing/collision accounted |
| How does a designer build a movement technique? | As a contact program: locomotion pattern, turn curve, impulse profile, per-limb force site, surface response. The kernel produces the motion; balance is explicit and testable. | Target design; kernel data path exists |
| Does it only work for humanoids? | The contract has eight per-limb channels; a six-leg stance uses the same budget, support, solve, and coupling path. Gait is data, not a species branch. | Kernel boundary implemented; PCMF prototype is humanoid |
| What about the one-tick delay? | The coupling layer predicts the current report from the last actual report, serves it to the kernel, and corrects against the actual report after the pose is evaluated. | Motion scheduler prototype implemented; full latency matrix specified |
| What about the animation stack? | A compact physics-coupled motion field (PCMF): a continuous field of phase-parameterized primitives plus one contact-constrained solve and per-limb force feedback. | Prototype implemented; gates apply |
| Why not a learned model? | The displacement layer has no network, training data, or inference. Cost is fixed per tick and scales with contacts, not with a model. | Measured for the kernel |
| What about performance? | PCMF performance and scaling are future work. No current character-count or frame-time requirement is enforced, and no PCMF benchmark is claimed. | Future work; not measured |

The full claim boundary is in [Positioning](Docs/Architecture/Positioning.md). CBL claims the displacement kernel, the coupling contract, the morphology-neutral channel model, and the PCMF design. It does not claim Motion Matching, inertialization, foot IK, foot lock, ground rebase, capsule movement, or the animation assets.

## What is implemented

- Deterministic kernel: 48-byte quantized canonical state, 60 Hz fixed tick, authority arbitration, contact budget, friction cones, energy projection, support constraint, collide-and-slide, replay hashing, and a stable C ABI.
- Contract: fixed-capacity `MotionQuery`, `MotionReport`, and `MotionLedger`; authority modes; residual ledger. The target motion extension carries facing/height, per-limb force/impulse, and prediction fields.
- Morphology-neutral coupling: eight per-limb channels; a six-leg slice through the same budget, solve, and coupling path.
- Three showcase layers: fused kernel + PCMF Demo body with real UAL avatar, real-UAL clip physics showcase, and PCMF-only animation showcase; borrowed reference modes remain available.
- C++20, CMake 3.24 or newer, OpenGL 3.3, and a C ABI for C#, GDScript, Rust, and engine plugins.

Known limitations: the PCMF is a bounded humanoid prototype, not a measured production result. The binary field asset, coverage optimizer, quality-vs-clips gate, full terrain matrix, and performance/scale targets remain specified work. Height/facing/collision are accounted, not contact-impulse physical. Kernel fixed-point is bitwise; the PCMF prototype is deterministic for the same input sequence, and full decision-record replay is specified. See [Claim boundary](Docs/Architecture/ClaimBoundary.md) and [Status](Docs/Architecture/Status.md).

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
| Physics kernel | Canonical state, authority, contact budget, friction, impulses, energy, collide-and-slide, facing, height | `Cbl/Core/`, `Cbl/Math/` | CBL contribution; core implemented |
| Coupling layer | Motion contract, plan slots, fixed tick, prediction, correction, lease, debt ledger | `Cbl/Coupling` | CBL contribution; prototype implemented |
| Animation layer | Generic compact field, discrete pattern, phase proposal, contact-plan draft, contact-constrained solve, force feedback, pose/report; biped data supplied by the host | `Cbl/Animation/Pcmf/`; reference data in `Demo/Reference/Pcmf/` | Prototype implemented for a humanoid reference; borrowed Motion Matching backend remains in `Demo/Reference/Animation`/`Demo/Animation` |

For the design, start with [Docs/Architecture/Overview.md](Docs/Architecture/Overview.md). The claim boundary, target designs, PCMF, and acceptance gates are in [Positioning](Docs/Architecture/Positioning.md), [Latency](Docs/Architecture/Latency.md), [Motion adaptation](Docs/Architecture/MotionAdaptation.md), and [PCMF acceptance gates](Docs/Architecture/AnimationSystemReview.md). The normative long form is the LaTeX paper in [Docs/Paper/](Docs/Paper/README.md).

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
Build\run-demo.bat -Mode fused              rem Demo body (default)
Build\run-demo.bat -Mode physics            rem real UAL clip physics showcase
Build\run-demo.bat -Mode animation          rem PCMF blend presets
Build\run-demo.bat -Mode physics -Terrain stairs   rem terrain selectable at launch
Build\run-demo.bat -Mode animation --preset 1      rem Walk->Jog blend preset
Build\run-demo.bat -Mode capsule                   rem capsule reference
Build\run-demo.bat -Check                   rem layer smoke + retarget gate + screenshot
Build\cbl.bat -Task run -Mode fused         rem scripted launch
```

| Mode | What runs | Documentation |
|---|---|---|
| `fused` (default) | Kernel contact/force body + full PCMF field + plan/correction; course terrain and debug HUD | [Demo](Docs/Implementation/Demo.md) |
| `physics` | One auto-played UAL clip driven by the kernel; force, displacement, slip, per-foot load, clip/terrain UI | [Demo](Docs/Implementation/Demo.md) |
| `animation` (`pcmf` alias) | Reference body with PCMF blending presets (Walk→Jog, direction sweep, turn) and four terrains | [PCMF showcase](Docs/Implementation/PcmfPreview.md) |
| `reference` / `reference-animation` / `capsule` | Borrowed Motion Matching fused/pure-animation reference and capsule-only kernel reference | [Animation Lab](Docs/Testing/AnimationLab.md), [Physics Lab](Docs/Testing/PhysicsLab.md) |

Every showcase run writes `demo.log`, `input.log`, and `ticks.csv` under `Build/out/logs` (override with `--log-dir`); `--log-selftest` validates the session. The three showcase layers draw the PCMF HUD; `F1` hides it and `Ctrl+Q` quits. The reference AnimationLab modes keep their own options/animation/performance/physics panel: it starts in English and switches to Chinese with `F3` or `--debug-language zh`; `F2` collapses it. See [Debug UI](Docs/Implementation/DebugUi.md).

## Integration

| Consumer | Entry point |
|---|---|
| C++ kernel host | `#include <Cbl/Cbl.h>` |
| Coupling host | `#include <Cbl/Coupling/Contract.h>`, `#include <Cbl/Coupling/MotionScheduler.h>` |
| PCMF backend | `#include <Cbl/Animation/Pcmf/Pcmf.h>` |
| C ABI host | `#include <Cbl/Abi/CblAbi.h>` |
| Engine host | [Host integration](Docs/Reference/HostIntegration.md) |

## Repository layout

| Path | Content |
|---|---|
| `Cbl/` | Engine-agnostic physics kernel, motion contract/scheduler, and PCMF prototype |
| `Cbl/Coupling/` | Motion contract, latch scheduler, motion scheduler, and ledgers |
| `Cbl/Animation/Pcmf/` | PCMF prototype |
| `Demo/Reference/Animation/` | Borrowed Motion Matching/foot-lock/grounding reference runtime (include prefix `Animation/`) |
| `Demo/Reference/Bridge/` | Kernel animation report to coupling snapshot bridge (include prefix `Bridge/`) |
| `Demo/` | Reference host: shared kit, animation adapter, three showcase layers, and borrowed reference modes |
| `Test/` | Kernel, acceptance, host, and framework tests |
| `Benchmarks/` | Kernel and animation micro-benchmarks |
| `Docs/` | Architecture, implementation, testing, research, reference, animation production, and paper |
| `Build/` | CMake modules, batch scripts, and generated output |

## Testing

```cmd
Build\cbl.bat -Task test       rem 75 CTest entries, 656 GoogleTest cases
Build\cbl.bat -Task gate       rem clang-cl strict warnings
Build\cbl.bat -Task format     rem clang-format 23.1.2 baseline
Build\cbl.bat -Task lint       rem source-pattern scan
```

CTest registers one entry per test target. The 75 entries cover the kernel, acceptance, animation, physics, demo probes, and benchmarks; the nine GoogleTest binaries contain 656 cases. For the target list, probe matrix, and acceptance evidence, see [Docs/Testing/README.md](Docs/Testing/README.md).

## Documentation

| Topic | Document |
|---|---|
| Documentation index and conventions | [Docs/README.md](Docs/README.md) |
| Positioning and claim boundary | [Docs/Architecture/Positioning.md](Docs/Architecture/Positioning.md) |
| Architecture overview | [Docs/Architecture/Overview.md](Docs/Architecture/Overview.md) |
| Latency target | [Docs/Architecture/Latency.md](Docs/Architecture/Latency.md) |
| Claim boundary | [Docs/Architecture/ClaimBoundary.md](Docs/Architecture/ClaimBoundary.md) |
| Phase model | [Docs/Architecture/PhaseModel.md](Docs/Architecture/PhaseModel.md) |
| Contact plan | [Docs/Architecture/ContactPlan.md](Docs/Architecture/ContactPlan.md) |
| Motion contract | [Docs/Architecture/Contract.md](Docs/Architecture/Contract.md) |
| Field asset | [Docs/Architecture/FieldAsset.md](Docs/Architecture/FieldAsset.md) |
| Status matrix | [Docs/Architecture/Status.md](Docs/Architecture/Status.md) |
| Motion adaptation | [Docs/Architecture/MotionAdaptation.md](Docs/Architecture/MotionAdaptation.md) |
| PCMF acceptance gates | [Docs/Architecture/AnimationSystemReview.md](Docs/Architecture/AnimationSystemReview.md) |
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
