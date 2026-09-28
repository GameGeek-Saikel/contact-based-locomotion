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
</p>

> **Scope**: the repository front page: what CBL is, real status, documentation entry points, build and run instructions, coding standard and third-party licences.
> **Authority**: explanatory — status and numbers are authoritative in [Docs/Testing.md](Docs/Testing.md) and [Docs/Roadmap.md](Docs/Roadmap.md).
> **Status**: the M0 kernel is complete and has passed its exit gate; M1–M4 have not started.
> **Last verified**: 2026-09-28 against the working tree (commit c051f74).
> **Related**: documentation entry [Docs/00-index.md](Docs/00-index.md), glossary [Docs/Glossary.md](Docs/Glossary.md).
> **Maintenance**: this page is an entry point and index only; it never duplicates numbers that change with the code.

**On this page**: five-minute orientation · status · documentation · architecture · repository layout · building · running the test scene · the 3D test scene · debug visualisation · testing · coding standard · third-party · licence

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
2. **Build and test** (Windows, verified): `scripts\build.cmd -Action All`.
3. **Watch it run**: `scripts\run-demo.cmd` opens the 3D test scene.
4. **Read next**: [`Docs/00-index.md`](./Docs/00-index.md) picks a reading route; the
   [glossary](./Docs/Glossary.md) explains every abbreviation used below.

## Status

| Phase | Deliverable | State |
|---|---|---|
| — | Specification and documentation set | Complete |
| — | Build framework, coding-standard gates, test harness, CI | Complete |
| — | 3D test scene (terrain, character, animation, debug view) | Complete |
| M0 | Engine-agnostic kernel: quantised state, constant physics rate, float + fixed-point integrators, ECS contracts, authority arbitration, contact contract, support aggregation, contact budget, impulse solving, peer coupling, collide-and-slide, C ABI, reference geometry adapter, acceptance suite | **Complete** (exit gate passed) |
| M1 | Host integration (single backend), A-1–A-4 measurements | Not started |
| M2 | Animation interface (four sensory quantities) + foot-slide CI metric | Not started |
| M3 | Non-humanoid vertical slice (hexapod) | Not started |
| M4 | LDF schema + bake/edit tooling | Not started |

The exact test count, the acceptance evidence and the open exit criteria live in
[`Docs/Testing.md`](./Docs/Testing.md) and [`Docs/Roadmap.md`](./Docs/Roadmap.md) — this page does
not duplicate numbers that change with the code.

## Documentation

| Document | Contents | Authority |
|---|---|---|
| [`CBL架构实现规范.md`](./CBL架构实现规范.md) | The specification: layering, data structures, algorithms, timing, budgets, acceptance (Chinese) | **Normative** |
| [`Docs/00-index.md`](./Docs/00-index.md) | Reading routes, authority level of each document, “I want to do X → read Y” | Explanatory |
| [`Docs/Glossary.md`](./Docs/Glossary.md) | Terms, abbreviations and quantity symbols | Binding on wording |
| [`Docs/KernelArchitecture.md`](./Docs/KernelArchitecture.md) | Module map (new `Math/Physics/Contacts/Locomotion/Replay/Ecs/Time/Abi` layout), dependency direction, invariants, per-stage status | Explanatory |
| [`Docs/NumericModel.md`](./Docs/NumericModel.md) | Quanta, three-layer representation, error model, float vs fixed promises | Explanatory |
| [`Docs/EcsContract.md`](./Docs/EcsContract.md) | The three ECS deliverables and the hard rules | Binding |
| [`Docs/Dependencies.md`](./Docs/Dependencies.md) | Dependency whitelist, standardised replacements, self-authored register, defect policy | Binding |
| [`Docs/HostIntegration.md`](./Docs/HostIntegration.md) | Snapshot contract, integration steps, reference adapter, per-engine conventions, pitfalls | Explanatory |
| [`Docs/CAbi.md`](./Docs/CAbi.md) | Stable C ABI: self-checks, error codes, binding examples, layout locking | Binding |
| [`Docs/Testing.md`](./Docs/Testing.md) | How to run, suite list with case counts, acceptance matrix, measured error budget, CI jobs | Explanatory |
| [`Docs/BuildGates.md`](./Docs/BuildGates.md) | Local clang-cl gate, format gate, sanitizer gate, known traps | Explanatory |
| [`Docs/ImplementationNotes.md`](./Docs/ImplementationNotes.md) | Decisions frozen where the spec is silent, and retracted figures | Record |
| [`Docs/Roadmap.md`](./Docs/Roadmap.md) | Phase exit criteria, spec clauses still to be written, open questions | Plan |
| [`Docs/PerformanceBudget.md`](./Docs/PerformanceBudget.md) | Host-side animation/memory budgets and the measurement method | Explanatory |
| [`Docs/Research/IndustryPractice.md`](./Docs/Research/IndustryPractice.md) | Industry practice and reference values (explicitly non-normative) | Reference |

## Architecture

```
Input  →  Intent       Input / IntentResolver
              ↓ MotionIntent
          StateAuthority        state arbitration → AuthorityGrant
              ↓ AuthorityGrant
          ImpulseSolver         impulse → contact gating → budget → integration → collide-and-slide
              ↓ MomentumState + ContactSet
          AnimationCoupling     consumes four sensory quantities, returns AnimGaitState (1 tick delay)
```

| Module | Responsibility |
|---|---|
| `InputCapture` | Sampling, denoising, timestamps, device normalisation |
| `IntentResolver` | Merge, quantise, frame transform, buffering |
| `StateAuthority` | State layers, arbitration, authority grants |
| `ImpulseSolver` | Impulse, gating, budget, integration, sweeps |
| `ContactSystem` | Probes, debounce, snapshot, wrench summation |
| `AnimationCoupling` | Sensory input, `AnimGaitState` output |
| `DataLayer` | `LDF` locomotion description packages (read-only queries) |

This is the **specification-level** decomposition. The code decomposition is the eight kernel
modules listed under [Repository layout](#repository-layout); the mapping between the two is in
[`Docs/KernelArchitecture.md`](./Docs/KernelArchitecture.md).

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
  ThirdParty/
    glad/      generated OpenGL loader (vendored, no Python needed to build)
Test/          test suites (case counts in Docs/Testing.md)
Bench/         kernel micro-benchmarks (CBL_BUILD_BENCH=ON)
CMake/         shared CMake helpers and package config
Docs/          documentation set and assets
Scripts/       build and run wrappers
Tools/         reserved for standalone tool programs
ThirdParty/    vendored kernel dependencies (CNL fixed-point, xxHash), upstream layout kept as-is
Build/         build output (not under version control)
Host/          (planned) unreal / unity / custom real-engine adapters
Data/          (planned) LDF schema and bake tooling
Debug/         (planned) probe view and replay
```

The real-engine adapters and tooling under `Host/`, `Data/` and `Debug/` **do not exist yet** and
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

Third-party dependencies are fetched at configure time, so the first configure takes a few minutes:
**SDL3** (windowing, input, GL context), **glm** (math), **cgltf** (glTF parsing), **stb** (PNG
encoding), **Dear ImGui** (debug HUD) and **GoogleTest** (tests only). The **glad** OpenGL loader is
generated but vendored in-tree, so building needs no Python. The kernel itself depends only on two
whitelisted third parties — **CNL** (fixed-point arithmetic) and **xxHash** (hashing) — whose sources
are vendored in-tree, so building the kernel needs no network.

### Windows (verified)

The reference machine keeps its toolchain inside Visual Studio BuildTools, which is not on `PATH`,
so `Scripts/build.ps1` imports the `vcvars64` environment before driving CMake:

```cmd
scripts\build.cmd -Action All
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
scripts\build.cmd -Action All -SshGit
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
(`scripts\build.cmd -Action All -SshGit`), then the launcher only has to build. If the build
directory is still unconfigured it says so and keeps the window open.

```cmd
scripts\run-demo.cmd
scripts\run-demo.cmd --anim Sprint_Loop --cam-distance 4
```

The executable embeds its asset directory at build time, so it can be started from any working
directory. SDL3 is linked statically, so no extra runtime DLL is required beyond the MSVC runtime.

### Controls

| Input | Orbit mode (default) | Fly mode |
|---|---|---|
| Left / right mouse drag | Orbit around the target — the cursor is captured, so rotation is unbounded | Free look |
| Middle mouse drag | Pan the target | — |
| Wheel | Zoom | Adjust flight speed |
| `W` / `A` / `S` / `D` | — | Forward / left / back / right |
| `Q` / `E` | — | Down / up |
| `Shift` | — | Sprint (3x) |
| `F` | Switch to fly mode | Switch to orbit mode |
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

**Case counts, the acceptance matrix and the measured error budget live in
[`Docs/Testing.md`](./Docs/Testing.md)**, together with the CI jobs. The local gates (MSVC, clang-cl,
clang-format, sanitizers) and their traps are in [`Docs/BuildGates.md`](./Docs/BuildGates.md).

## Coding standard

C++ code follows the project's `C++ 开发手册`, whose engine-independent chapters are binding for
`Cbl/`:

| Rule | Setting |
|---|---|
| Language standard | ISO/IEC 14882:2020 (C++20), no C++23, no compiler extensions, no modules |
| Exceptions | Not used; errors travel as return values, error codes or `std::optional` |
| RTTI | Avoided by default |
| Naming | `PascalCase` for types, functions, variables, members, constants, namespaces and files; `I`/`E`/`T` prefixes; `b` prefix for booleans; `In`/`Out`/`InOut` parameter prefixes |
| Formatting | 4 spaces, no tabs, 120 columns, Allman braces, `.clang-format` provided |
| Warnings | All compiler warnings are errors (`/W4 /WX`, `-Wall -Wextra -Wpedantic -Werror`) |
| Layout | Hot data blocks are plain `struct`s with `static_assert`s on size, alignment and trivial copyability |
| Wording | No industry jargon in comments or documents (manual 2.8.2); a space between Chinese and Latin text or digits (manual 2.8.3); see [`Docs/Glossary.md`](./Docs/Glossary.md) |

The manual does not cover CMake, testing, CI, git workflow or ECS; those are defined by this
repository instead.

## Third-party

| Dependency | Role | License |
|---|---|---|
| [SDL3](https://github.com/libsdl-org/SDL) | Window, input, OpenGL context | Zlib |
| [glm](https://github.com/g-truc/glm) | Vector, matrix and quaternion math | MIT |
| [cgltf](https://github.com/jkuhlmann/cgltf) | glTF 2.0 parsing | MIT |
| [stb](https://github.com/nothings/stb) | PNG encoding (`stb_image_write`) | MIT / Unlicense |
| [glad](https://github.com/Dav1dde/glad) | OpenGL entry-point loading (generated, vendored) | MIT |
| [Dear ImGui](https://github.com/ocornut/imgui) | Debug HUD overlay | MIT |
| [CNL (Compositional Numeric Library)](https://github.com/johnmcfarlane/cnl) | Kernel fixed-point and quantised arithmetic (vendored) | Boost 1.0 |
| [xxHash](https://github.com/Cyan4973/xxHash) | Kernel stable state hashing (XXH64, vendored) | BSD-2-Clause |
| [GoogleTest](https://github.com/google/googletest) | Test framework (tests only) | BSD-3-Clause |
| [Universal Animation Library](https://quaternius.com) | Character and 43 animations in `Demo/Assets/` | CC0 1.0 |

See [`THIRD-PARTY-NOTICES.md`](./THIRD-PARTY-NOTICES.md) for the full copyright notices and license
texts of every dependency. The kernel's dependency whitelist and defect policy are in
[`Docs/Dependencies.md`](./Docs/Dependencies.md).

## License

[MIT](./LICENSE) © 2026 Saikel-Orado-Liu aka GameGeek-Saikel
