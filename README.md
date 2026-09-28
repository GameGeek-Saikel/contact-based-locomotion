<h1 align="center">Contact-Based Locomotion (CBL)</h1>

<p align="center">
  <img src="docs/assets/debug-view.png" alt="CBL test scene with skeleton and foot-contact probes" width="100%"/>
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
  <img alt="status" src="https://img.shields.io/badge/kernel-M0--A%20data%20architecture-brightgreen"/>
</p>

CBL is an engine-agnostic locomotion core for 3D games, built on one explicit pipeline:
**state → intent → impulse → contact gating → integration**.
Displacement authority is a first-class object with explicit grant, revoke and stack operations;
every frame's linear momentum ownership, angular momentum ownership, thrust authority and budget
ownership is read from an `AuthorityGrant`. The kernel has no engine dependency and never touches a
graphics API — `core/` is required to compile and pass its whole test suite with no engine present.

This repository currently holds the **specification**, the **C++20 build framework**, and a
**3D test scene** used to observe locomotion behaviour. The kernel's M0-A data architecture is
implemented; M0-B has not started (see [Status](#status)).

## Documentation

| Document | Contents |
|---|---|
| [`CBL架构实现规范.md`](./CBL架构实现规范.md) | The specification: layering, data structures, algorithms, timing, budgets, acceptance criteria (Chinese) |
| [`docs/KernelDataArchitecture.md`](./docs/KernelDataArchitecture.md) | M0-A kernel data architecture: layers, invariants, module map, deferred interfaces |
| [`docs/NumericAndConsistency.md`](./docs/NumericAndConsistency.md) | Quantisation, error budget, physics vs submission rates, floating-point discipline, industry practice |
| [`docs/ECSIntegration.md`](./docs/ECSIntegration.md) | Component/system contracts and per-engine ECS mapping |
| [`docs/ReuseAndDependencies.md`](./docs/ReuseAndDependencies.md) | Dependency whitelist, self-authored registry, third-party defect policy |
| [`docs/TestingAndAcceptance.md`](./docs/TestingAndAcceptance.md) | Test taxonomy, acceptance matrix, CI gates |

## Status

| Phase | Deliverable | State |
|---|---|---|
| — | Specification | Complete |
| — | Build framework, coding-standard gates, unit-test harness | Complete |
| — | 3D test scene (terrain, character, animation, debug view) | Complete |
| M0-A | Kernel data architecture: quantised canonical state, constant physics-rate scheduling, Verlet integrator, ECS contracts, consistency suite | **Complete** |
| M0-B | Kernel rest: authority arbitration, contact/probes, thrust distribution, collide-and-slide | Not started |
| M1 | Host integration (single backend), A-1–A-4 measurements | Not started |
| M2 | Animation interface (four sensory quantities) + foot-slide CI metric | Not started |
| M3 | Non-humanoid vertical slice (hexapod) | Not started |
| M4 | LDF schema + bake/edit tooling | Not started |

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

## Repository layout

```
core/          engine-agnostic kernel (M0-A data architecture implemented)
  include/     public headers: fixed, numeric, state, time, impulse, consistency, ecs, input
  src/         non-inline implementations
third_party/   vendored kernel dependencies (CNL fixed-point, xxHash)
data/          LDF schema and bake tooling (not implemented yet)
host/          unreal / unity / custom adapters (not implemented yet)
debug/         probe view and replay (not implemented yet)
demo/          3D test scene: SDL3 + OpenGL 3.3 core + cgltf
  assets/      CC0 character asset and animation library
  src/
    Animation/ skeletal animation evaluation
    Asset/     glTF 2.0 loading into CPU-side asset data
    Core/      command line, SDL3 window, frame input, screenshot, demo runner
    Debug/     immediate-mode line renderer, character view, ImGui HUD
    Math/      glm-backed vector/quaternion/matrix aliases
    Render/    meshes, vertex layouts, shaders, skinned model, PNG writer
    Scene/     camera, test scene, scene collision
    Shaders/   GLSL sources
  third_party/
    glad/      generated OpenGL loader (vendored, no Python needed to build)
test/          framework and toolchain sanity tests
cmake/         shared CMake helpers and package config
docs/          documentation assets
scripts/       build and run wrappers
tools/         reserved for standalone tool programs
```

## Building

### Requirements

| Requirement | Notes |
|---|---|
| CMake | 3.24 or newer |
| C++ compiler | C++20; MSVC 19.51+ verified, GCC/Clang expected to work |
| Ninja | Optional but used by the presets |
| GPU driver | OpenGL 3.3 core; 4.6 is requested with `--gl auto` and falls back to 3.3 |
| Network | Needed once, to fetch dependencies at configure time |

Third-party dependencies are fetched at configure time, so the first configure takes a few minutes:
**SDL3** (windowing, input, GL context), **glm** (math), **cgltf** (glTF parsing), **stb** (PNG encoding),
**Dear ImGui** (debug HUD) and **GoogleTest** (tests only). The **glad** OpenGL loader is generated but
vendored in-tree, so building needs no Python. The kernel itself depends only on two whitelisted third
parties — **CNL** (fixed-point arithmetic) and **xxHash** (hashing) — whose sources are vendored
in-tree, so building the kernel needs no network.

### Windows (verified)

The reference machine keeps its toolchain inside Visual Studio BuildTools, which is not on `PATH`,
so `scripts/build.ps1` imports the `vcvars64` environment before driving CMake:

```cmd
scripts\build.cmd -Action All
```

`build.cmd` is a thin wrapper that invokes PowerShell with `-ExecutionPolicy Bypass`; some machines
set the policy to `AllSigned`, which would otherwise refuse to load the unsigned script. The override
applies to that process only and changes no machine-wide setting. To call the script directly:

```powershell
pwsh -ExecutionPolicy Bypass -File scripts/build.ps1 -Action All
```

If HTTPS access to GitHub is blocked on your network, fetch the dependencies over SSH instead.
This matters most for the **first** configure, which is the only step that touches the network:

```cmd
scripts\build.cmd -Action All -SshGit
```

Git is configured to fail rather than wait: a transfer slower than 1 KB/s for ten seconds is
aborted, so an unreachable host reports an error instead of appearing to freeze. The repository
URLs chosen here are stored in `CMakeCache.txt` and reused by later builds.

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
| `CBL_BUILD_TESTS` | `ON` | Build the test suite |
| `CBL_BUILD_DEMO` | `ON` | Build the 3D test scene |
| `CBL_SDL3_REPOSITORY` / `CBL_SDL3_TAG` | HTTPS / `release-3.4.16` | SDL3 source |
| `CBL_GOOGLETEST_REPOSITORY` / `CBL_GOOGLETEST_TAG` | HTTPS / `v1.18.0` | GoogleTest source |
| `CBL_CGLTF_REPOSITORY` / `CBL_CGLTF_TAG` | HTTPS / `v1.15` | cgltf source |
| `CBL_GLM_REPOSITORY` / `CBL_GLM_TAG` | HTTPS / `1.0.3` | glm source |
| `CBL_STB_REPOSITORY` / `CBL_STB_TAG` | HTTPS / pinned commit | stb source |
| `CBL_IMGUI_REPOSITORY` / `CBL_IMGUI_TAG` | HTTPS / `v1.92.9b` | Dear ImGui source |
| `CBL_CHECK_HEADER_SELF_CONTAINMENT` | `ON` in presets | Compile every header standalone (manual 2.2.1) |
| `CBL_BUILD_KERNEL` | `ON` | Build the engine-agnostic kernel library (`CBLKernel`) |
| `CBL_INSTALL` | `ON` | Export a CMake package config so hosts can `find_package(CBL)` |
| `CBL_DISABLE_RTTI` | `ON` | Disable RTTI on kernel targets (manual 5.2) |
| `CBL_STRICT_FP` | `ON` | Pin floating-point discipline: no FMA contraction, no fast-math |

## Running the test scene

Build first (see [Building](#building)), then launch the executable directly:

```bash
build/out/dev/demo/CBLDemo.exe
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

**Controls**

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
build/out/dev/demo/CBLDemo.exe --frames 50 --hidden --no-vsync --cam-distance 3.4 --screenshot shot.png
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

## Debug visualization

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
ctest --test-dir build/out/dev --output-on-failure
```

The suite has two halves. The framework half covers toolchain and coding-standard gates: C++20
language level, fixed-width integer sizes, compact data-block layout, `std::optional` as the
recoverable-error channel, and scoped enums with explicit underlying types. The kernel half
(`CBLKernelTests`, 105 cases) covers quantisation and its error bounds, canonical-state invariants,
constant-physics-rate scheduling (configurable 40–240 Hz, tick-rate independent), energy-budget projection, a term-wise exact decomposition (impulse / sustained acceleration / implicit damping) with a trapezoidal position update
against the closed-form free-fall solution, component/system contracts, storage-agnostic
conformance, replay/rollback determinism, and a golden-vector regression lock. `KernelConstraints`
is a `cmake -P` static check for banned constructs plus the dependency whitelist, and
`scripts/format-check.ps1` runs the clang-format gate against the local LLVM 23.1.2 build; CI pins PyPI `clang-format==23.1.1`, verified byte-identical to 23.1.2 on this repository.

## Coding standard

C++ code follows the project's `C++ 开发手册`, whose engine-independent chapters are binding for
`core/`:

| Rule | Setting |
|---|---|
| Language standard | ISO/IEC 14882:2020 (C++20), no C++23, no compiler extensions, no modules |
| Exceptions | Not used; errors travel as return values, error codes or `std::optional` |
| RTTI | Avoided by default |
| Naming | `PascalCase` for types, functions, variables, members, constants, namespaces and files; `I`/`E`/`T` prefixes; `b` prefix for booleans; `In`/`Out`/`InOut` parameter prefixes |
| Formatting | 4 spaces, no tabs, 120 columns, Allman braces, `.clang-format` provided |
| Warnings | All compiler warnings are errors (`/W4 /WX`, `-Wall -Wextra -Wpedantic -Werror`) |
| Layout | Hot data blocks are plain `struct`s with `static_assert`s on size, alignment and trivial copyability |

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
| [CNL (Compositional Numeric Library)](https://github.com/johnmcfarlane/cnl) | Kernel fixed-point and quantised arithmetic | Boost 1.0 |
| [xxHash](https://github.com/Cyan4973/xxHash) | Kernel stable state hashing (XXH64) | BSD-2-Clause |
| [GoogleTest](https://github.com/google/googletest) | Test framework (tests only) | BSD-3-Clause |
| [Universal Animation Library](https://quaternius.com) | Character and 43 animations in `demo/assets/` | CC0 1.0 |

See [`THIRD-PARTY-NOTICES.md`](./THIRD-PARTY-NOTICES.md) for the full copyright notices and license texts of every dependency.

## License

[MIT](./LICENSE) © 2026 Saikel-Orado-Liu aka GameGeek-Saikel
