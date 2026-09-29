<h1 align="center">Contact-Based Locomotion (CBL)</h1>

<p align="center">
  <img src="Docs/Assets/debug-view.png" alt="CBL test scene with skeleton and foot-contact probes" width="100%"/>
</p>

<p align="center">
  <strong>English</strong>
  &nbsp;·&nbsp;
  <a href="./README.zh-CN.md">简体中文</a>
</p>

<p align="center">
  <img alt="language" src="https://img.shields.io/badge/language-C%2B%2B20-blue"/>
  <img alt="license" src="https://img.shields.io/badge/license-MIT-green"/>
  <img alt="graphics" src="https://img.shields.io/badge/renderer-OpenGL%203.3%20core-orange"/>
  <img alt="status" src="https://img.shields.io/badge/kernel-M0%20complete-brightgreen"/>
  <img alt="status" src="https://img.shields.io/badge/M1%20host%20backend-in%20progress-yellow"/>
</p>

> **Scope**: the repository front page: what CBL is, real status, documentation entry points, build and run instructions.
> **Authority**: explanatory — status and numbers are authoritative in [Docs/Testing.md](Docs/Testing.md) and [Docs/Roadmap.md](Docs/Roadmap.md).
> **Status**: the M0 kernel is complete and has passed its exit gate; **M1 is in progress** — the kernel gaps (input merge / impulse profile / locomotion pattern / forced-momentum channel) and an engine-free host backend are in place. What remains (visible-demo telemetry, real-engine hosts) is tracked in [Roadmap.md](Docs/Roadmap.md).
> **Last verified**: against the working tree.
> **Related**: documentation entry [Docs/00-index.md](Docs/00-index.md), glossary [Docs/Glossary.md](Docs/Glossary.md).
> **Maintenance**: this page is an entry point and index only; it never duplicates numbers that change with the code.

**On this page**: five-minute orientation · status · documentation · architecture · repository layout · building · running the test scene · the 3D test scene · debug visualisation · testing · licence

CBL is an engine-agnostic locomotion kernel for 3D games, built on one explicit pipeline:
**state → intent → impulse → contact gating → integration**. Displacement authority is a
first-class object with explicit grant, revoke and stack operations, and every frame's linear
momentum ownership, angular momentum ownership, thrust authority and budget ownership is read
from an `AuthorityGrant`. The kernel has no engine dependency and never touches a graphics API:
`Cbl/` must compile and pass its whole test suite with no engine present.

The repository holds the **specification**, the **C++20 build framework**, the **engine-agnostic
kernel**, a **reference host geometry adapter**, and a **3D test scene** used to observe locomotion
behaviour. The M0 kernel is complete and has passed its exit gate; M1–M4 have not started
(see [Status](#status)).

## Five-minute orientation

1. **What works today**: the quantised canonical state, the constant physics-rate scheduler, the
   float and fixed-point integrators, authority arbitration, the contact contract, support
   aggregation, contact budgets, impulse solving, peer coupling, collide-and-slide, the stable
   C ABI, and a reference geometry adapter — all covered by a passing test suite.
2. **Build and test** (Windows, verified): `Scripts\build.cmd -Action All`.
3. **Watch it run**: `Scripts\run-demo.cmd` opens the 3D test scene.
4. **Read next**: [`Docs/00-index.md`](./Docs/00-index.md) picks a reading route; the
   [glossary](./Docs/Glossary.md) explains every abbreviation used below.

## Status

The M0 kernel is complete and has passed its exit gate; **M1 is in progress**. The phase table,
exit criteria and open items live in [`Docs/Roadmap.md`](./Docs/Roadmap.md); the test evidence and
every measured number live in [`Docs/Testing.md`](./Docs/Testing.md). This page does not duplicate
numbers that change with the code.

## Documentation

| Document | Contents | Authority |
|---|---|---|
| [`CBL架构实现规范.md`](./CBL架构实现规范.md) | The specification: layering, data structures, algorithms, timing, budgets, acceptance (Chinese) | **Normative** |
| [`Docs/00-index.md`](./Docs/00-index.md) | Reading routes, authority level of each document, “I want to do X → read Y” | Explanatory |
| [`Docs/Glossary.md`](./Docs/Glossary.md) | Terms, abbreviations and quantity symbols | Binding |
| [`Docs/KernelArchitecture.md`](./Docs/KernelArchitecture.md) | Module map (`Cbl/Core/…` plus `Cbl/Math`, `Cbl/Ecs`, `Cbl/Abi`), dependency direction, invariants, per-stage status | Explanatory |
| [`Docs/NumericModel.md`](./Docs/NumericModel.md) | Quanta, three-layer representation, error model, float vs fixed promises | Explanatory |
| [`Docs/EcsContract.md`](./Docs/EcsContract.md) | The three ECS deliverables and the hard rules | Binding |
| [`Docs/Dependencies.md`](./Docs/Dependencies.md) | Dependency whitelist, standardised replacements, self-authored register, defect policy | Binding |
| [`Docs/HostIntegration.md`](./Docs/HostIntegration.md) | Snapshot contract, integration steps, reference adapter, per-engine conventions, pitfalls | Explanatory |
| [`Docs/CAbi.md`](./Docs/CAbi.md) | Stable C ABI: self-checks, error codes, binding examples, contract for layout | Binding |
| [`Docs/Testing.md`](./Docs/Testing.md) | How to run, suite list, acceptance matrix, measured error budget, CI jobs | Explanatory |
| [`Docs/BuildGates.md`](./Docs/BuildGates.md) | Local clang-cl gate, format gate, sanitizer gate, known traps | Explanatory |
| [`Docs/ImplementationNotes.md`](./Docs/ImplementationNotes.md) | Semantics frozen where the spec is silent, locked by tests | Binding |
| [`Docs/Roadmap.md`](./Docs/Roadmap.md) | Phase exit criteria, spec clauses still to be written, open questions | Plan |
| [`Docs/PerformanceBudget.md`](./Docs/PerformanceBudget.md) | Host-side animation/memory budgets and the measurement method | Explanatory |

## Architecture

The specification-level pipeline is **state → intent → impulse → contact gating → integration**;
displacement authority is read from an `AuthorityGrant` each frame. The module map, dependency
direction, invariants and per-stage status are in
[`Docs/KernelArchitecture.md`](./Docs/KernelArchitecture.md); the normative decomposition is in
spec §2.

## Repository layout

```
Cbl/           engine-agnostic kernel (M0 complete, no engine dependency); the include root
  Core/        the locomotion kernel proper
    Contacts/  contact contract, snapshot, probe requests, host conventions, support frame,
               contact budget, impulse solving, peer coupling, collide-and-slide
    Locomotion/ authority grants and arbitration, input snapshot
    Physics/   canonical state, state ops, working state, medium, energy budget, integrators
    Replay/    stable hashing, state hash, replay frames
    Time/      tick config, physics-rate scheduling, tick clock
  Math/        quanta, quantisation, fixed-point arithmetic, scalar aliases (knows nothing of locomotion)
  Ecs/         component and system contracts
  Abi/         stable C ABI facade
Demo/          reference host + 3D test scene: SDL3 + OpenGL 3.3 core + cgltf
  Host/Geometry/ reference geometry adapter: probes and sweeps, no GPU, no third party; shared by tests and benchmarks
  Assets/      CC0 character asset and animation library (43 animations, 65 joints)
  src/
    Animation/ skeletal animation evaluation
    Asset/     glTF 2.0 loading into CPU-side asset data
    Core/      command line, SDL3 window, frame input, screenshot, demo runner
    Debug/     immediate-mode line renderer, character view, ImGui HUD
    Math/      glm-backed vector/quaternion/matrix aliases
    Render/    meshes, vertex layouts, shaders, skinned model, PNG writer
    Scene/     camera, test scene, scene collision
    Shaders/   GLSL sources
Test/          test suites (suite list in Docs/Testing.md)
Bench/         kernel micro-benchmarks (CBL_BUILD_BENCH=ON)
CMake/         shared CMake helpers and package config
Docs/          documentation set and assets
Scripts/       build and run wrappers
Build/         build output (not under version control)
host/          (planned) unreal / unity / custom real-engine adapters
data/          (planned) LDF schema and bake tooling
debug/         (planned) probe view and replay
```

The real-engine adapters and tooling under `host/`, `data/` and `debug/` **do not exist yet** and
are marked planned. `Cbl/` is the library that gets installed and carries the ABI promise;
`Demo/Host/Geometry` is the reference host implementation — it is not installed, but the tests
and benchmarks are built on it.

## Building

### Requirements

| Requirement | Notes |
|---|---|
| CMake | 3.24 or newer. `CMakePresets.json` uses schema version 5, whose floor is 3.24, so it matches the `cmake_minimum_required` in the root `CMakeLists.txt` |
| C++ compiler | C++20; MSVC 19.51+ verified, GCC/Clang expected to work |
| Ninja | Optional but used by the presets |
| GPU driver | OpenGL 3.3 core; 4.6 is requested with `--gl auto` and falls back to 3.3 |
| Network | Needed once, to fetch the demo dependencies at configure time |

Every third-party dependency is fetched at configure time — no upstream source is stored in this
repository — so the first configure needs network and takes a few minutes: **SDL3** (windowing, input,
GL context), **glm** (math), **cgltf** (glTF parsing), **stb** (PNG encoding), **Dear ImGui** (debug
HUD), **GoogleTest** (tests only), and the two kernel dependencies **CNL** (fixed-point arithmetic)
and **xxHash** (hashing). The **glad** OpenGL loader is not stored either: the demo build runs the
upstream generator, so it needs Python 3 (no pip and no virtualenv).

### Windows (verified)

The reference machine keeps its toolchain inside Visual Studio BuildTools, which is not on `PATH`,
so `Scripts/build.ps1` imports the `vcvars64` environment before driving CMake:

```cmd
Scripts\build.cmd -Action All
```

`build.cmd` is a thin wrapper that invokes PowerShell with `-ExecutionPolicy Bypass`; some machines
set the policy to `AllSigned`, which would otherwise refuse to load the unsigned script. The override
applies to that process only and changes no machine-wide setting. To call the script directly:

```powershell
pwsh -ExecutionPolicy Bypass -File Scripts/build.ps1 -Action All
```

If HTTPS access to GitHub is blocked on your network, fetch the dependencies over SSH instead.
This matters most for the **first** configure, which is the only step that touches the network:

```cmd
Scripts\build.cmd -Action All -SshGit
```

Git is configured to fail rather than wait: a transfer slower than 1 KB/s for ten seconds is aborted,
so an unreachable host reports an error instead of appearing to freeze. The repository URLs chosen
here are stored in `CMakeCache.txt` and reused by later builds.

### Manual CMake

```bash
cmake --preset dev
cmake --build --preset dev
ctest --preset dev
```

### IDE / editor integration

No extra files are needed for a correct index — both presets turn on
`CMAKE_EXPORT_COMPILE_COMMANDS`, so after configuring you get a compilation database per build directory:

```text
Build/out/dev/compile_commands.json      ← one per dev / debug / release
```

**CLion** (pick either):

1. **Open as a CMake project (recommended)**: `File → Open` the repository root; CLion picks up the
   root `CMakePresets.json`. In `Settings → Build, Execution, Deployment → CMake` select the `dev`
   (or `debug`) preset and point the toolchain at your Visual Studio BuildTools. Every source under
   `Cbl/`, `Test/`, `Demo/` and `Bench/` then belongs to a concrete target.
2. **Open the compilation database**: keep the repository root as the project root and set
   `Settings → Advanced Settings → Compilation Database` to *Detect automatically* with
   `Build/out/dev`, or add that directory under *Add build directory*. This path does not run CMake,
   so configure once first (`Scripts\build.cmd -Action Configure`).

3. **Skip CMake integration entirely**: the repository ships a `.clangd` that points clangd at
   `Build/out/dev/compile_commands.json`, so navigation and completion work as soon as CLion's
   language engine is clangd (it silently falls back to inference if you have not configured yet).

  Whether CLion uses Presets mode lives in the **local** `.idea/` state, so this repository
  deliberately commits **no** `.idea` files — hand-writing them fights what CLion generates itself
  (measured: a wrong module file pointed the *project root* at the parent directory). Let CLion
  generate them:

  1. `File → Close Project`;
  2. delete `<repo root>\.idea\` if present (local state, never committed);
  3. `File → Open` and pick the **`contact-based-locomotion` folder itself** — not its parent
     `Projects\`, or CLion treats the parent as the project root;
  4. set *Preset* to `dev` under `Settings → Build, Execution, Deployment → CMake`.

  **Do not use `File → Attach to Project`** on a parent directory: that turns `Projects\` into the
  workspace root and floods the project view with unrelated projects.

> "This file does not belong to any project target" almost always means none of the paths above is
> active: a plain directory open has no CMake targets and no compilation database. Note also that
> `Demo/Host/Geometry` and `Demo/Host/Backend` are **separate static libraries** gated by
> `CBL_BUILD_KERNEL`, not by `CBL_BUILD_DEMO`.
>
> To pin a local toolchain (e.g. the IDE must be told to use clang-cl and Ninja explicitly), copy
> `CMakeUserPresets.json.example` to `CMakeUserPresets.json` (git-ignored) and edit the paths.

**VS Code**: install CMake Tools and open the root (presets are picked up the same way), or point
`C_Cpp.default.compileCommands` at `Build/out/dev`.

### Options

| Option | Default | Meaning |
|---|---|---|
| `CBL_WARNINGS_AS_ERRORS` | `ON` | Promote all compiler warnings to errors |
| `CBL_DISABLE_EXCEPTIONS` | `ON` | Compile the kernel without C++ exceptions |
| `CBL_BUILD_TESTS` | `ON` | Build the test suites |
| `CBL_BUILD_DEMO` | `ON` | Build the 3D test scene |
| `CBL_BUILD_KERNEL` | `ON` | Build the engine-agnostic kernel library (`CBLKernel`) |
| `CBL_BUILD_BENCH` | `OFF` | Build the kernel micro-benchmarks (`CBLKernelBench`, needs `CBL_BUILD_KERNEL`) and register the contact-load smoke test |
| `CBL_CHECK_HEADER_SELF_CONTAINMENT` | `ON` in presets | Compile every public header standalone (manual 2.2.1) |
| `CBL_INSTALL` | `ON` | Export a CMake package config so hosts can `find_package(CBL)` |
| `CBL_DISABLE_RTTI` | `ON` | Disable RTTI on kernel targets (manual 5.2) |
| `CBL_STRICT_FP` | `ON` | Pin floating-point discipline: no FMA contraction, no fast-math |
| `CBL_SDL3_REPOSITORY` / `CBL_SDL3_TAG` | HTTPS / `release-3.4.16` | SDL3 source |
| `CBL_GOOGLETEST_REPOSITORY` / `CBL_GOOGLETEST_TAG` | HTTPS / `v1.18.0` | GoogleTest source |
| `CBL_CGLTF_REPOSITORY` / `CBL_CGLTF_TAG` | HTTPS / `v1.15` | cgltf source |
| `CBL_GLM_REPOSITORY` / `CBL_GLM_TAG` | HTTPS / `1.0.3` | glm source |
| `CBL_STB_REPOSITORY` / `CBL_STB_TAG` | HTTPS / pinned commit | stb source |
| `CBL_IMGUI_REPOSITORY` / `CBL_IMGUI_TAG` | HTTPS / `v1.92.9b` | Dear ImGui source |

## Running the test scene

Build first (see [Building](#building)), then launch the executable directly:

```bash
Build/out/dev/Demo/CBLDemo.exe
```

or use the convenience launcher. It rebuilds first — an incremental build is quick, and doing so
removes the trap of silently launching a stale executable after a source change.

`run-demo.cmd` deliberately does **not** configure: configuring downloads the dependencies, and a
multi-minute download hidden behind a double click looks like a freeze. Configure once
(`Scripts\build.cmd -Action All -SshGit`), then the launcher only has to build. If the build
directory is still unconfigured it says so and keeps the window open.

```cmd
Scripts\run-demo.cmd
Scripts\run-demo.cmd --anim Sprint_Loop --cam-distance 4
```

The executable embeds its asset directory at build time, so it can be started from any working
directory. SDL3 is linked statically, so no extra runtime DLL is required beyond the MSVC runtime.

### Controls

| Input | Orbit mode (default) | Fly mode |
|---|---|---|
| Left / right mouse drag | Orbit around the target — the cursor is captured, so rotation is unbounded | Free look |
| Middle mouse drag | Pan the target | — |
| Wheel | Zoom | Adjust flight speed |
| `W` / `A` / `S` / `D` | Drive the character (camera-relative) | Forward / left / back / right (fly the camera) |
| `Q` / `E` | — | Down / up |
| `Shift` | — | Sprint (3x) |
| `F` | Cycle: follow-orbit → fixed-orbit → fly → follow-orbit | Cycle: fly → follow-orbit → fixed-orbit |
| `Esc` | Quit | Quit |

Switching to fly mode inherits the current eye position and view direction, so the image never jumps;
switching back restores the previous orbit framing. The feel can be tuned with `--look-sensitivity`,
`--pan-sensitivity` and `--invert-y`.

**Animations worth trying:** `Walk_Loop`, `Jog_Fwd_Loop`, `Sprint_Loop`, `Crouch_Fwd_Loop`,
`Jump_Start`, `Jump_Loop`, `Jump_Land`, `Roll`, `Swim_Fwd_Loop`, `Dance_Loop`.
Run `--list-anims` to see all 43.

| Flag | Meaning |
|---|---|
| `--width` / `--height` | Window size (default 1280x720) |
| `--frames <n>` | Render `n` frames then exit; `0` runs until quit |
| `--hidden` | Run with a hidden window (unattended smoke runs) |
| `--no-vsync` | Disable vertical sync |
| `--screenshot <path>` | Write the final frame to a PNG before exiting |
| `--gl <major>.<minor>` | Request a specific GL version; default `3.3`; `auto` walks 4.6 → 3.3 |
| `--model <path>` | Load a different glTF/GLB model |
| `--anim <name>` | Initial animation (default `Walk_Loop`); `none` keeps the bind pose |
| `--anim-speed <x>` | Animation playback rate |
| `--list-anims` | List every animation in the model and exit |
| `--cam-distance <n>` | Camera distance (default 9) |
| `--look-sensitivity <deg/px>` | Orbit sensitivity (default 0.35) |
| `--pan-sensitivity <factor>` | Middle-button pan sensitivity (default 1.0) |
| `--invert-y` | Invert the vertical orbit direction |
| `--camera-mode <orbit\|fly>` | Initial camera mode (default `orbit`) |
| `--debug <list>` | Debug visuals, comma separated: `skeleton,joints,axes,probes,trails,all` |
| `--no-debug` | Disable all debug visuals |
| `--debug-depth-test` | Let debug primitives participate in depth testing (default: drawn on top) |
| `--auto-walk` | Inject forward input every frame; pair with `--frames/--hidden` for unattended "the kernel really drives the character" acceptance |

Example — unattended capture of an animated frame:

```bash
Build/out/dev/Demo/CBLDemo.exe --frames 50 --hidden --no-vsync --cam-distance 3.4 --screenshot shot.png
```

## The 3D test scene

The scene is built procedurally and exists to exercise locomotion behaviour under later phases:

| Terrain | Purpose |
|---|---|
| Four material zones (asphalt / wet grass / sand / ice) | Traction blending α, material response (spec §6.3, §9.6) |
| Six-step staircase | Step-up and per-foot ground probing (spec §9.7) |
| Ramp | Slope handling and slope gravity component |
| Low wall and pillars | Step-over and obstacle avoidance |
| Raised platform | Landing absorption and drop (spec §12.1) |
| Narrow beam | Balance constraints (spec §9.12) |

The scene also registers a minimal collision representation (ground regions plus axis-aligned boxes)
so that foot probes can ray-cast downwards and report the hit point, normal and surface material.

## Debug visualisation

The character debug view is the observation surface for the animation interface (spec §13.1):
foot probes correspond to per-foot contact flags, the probe hit point is the planted point, and the
probed plane is the per-foot ground plane. Foot trails are the seed of the foot-slide health metric
(spec §13.6).

| Element | Description |
|---|---|
| Skeleton | 65 bone segments, cyan, follows the animated pose |
| Joints | 65 yellow crosses |
| Pose axes | Optional, drawn only on key nodes (`root`, `pelvis`, `spine_03`, `Head`, `ball_l/r`) |
| Foot probes | Downward 0.8 m ray from `ball_l`/`ball_r`; hit cross, material-coloured ray and normal arrow; red ray on a miss |
| Foot trails | 360-point ring buffer per foot (about 6 s at 60 fps) |

## Testing

```bash
ctest --test-dir Build/out/dev --output-on-failure
```

The suites cover the toolchain and coding-standard gates (C++20 language level, fixed-width integer
sizes, compact data-block layout, `std::optional` as the recoverable-error channel, scoped enums with
explicit underlying types) and the whole kernel: quantisation and its error bounds, canonical-state
invariants, constant physics-rate scheduling, energy-budget projection, a term-wise exact
decomposition with a trapezoidal position update against the closed-form free-fall solution,
component/system contracts, storage-agnostic conformance, replay/rollback determinism, host-level
end-to-end consistency, and golden-vector regression locks.

**The suite list, acceptance matrix, measured error budget and CI jobs live in
[`Docs/Testing.md`](./Docs/Testing.md)**; case counts are read from `ctest -N` rather than written
down. The local gates (MSVC, clang-cl, clang-format, sanitizers) and their traps are in
[`Docs/BuildGates.md`](./Docs/BuildGates.md).

## License

[MIT](./LICENSE) © 2026 Saikel-Orado-Liu aka GameGeek-Saikel
