# Build

CBL builds with CMake 3.24 or newer and a C++20 compiler. The supported Windows entry point is
`Build\cbl.bat`; CMake presets work on any platform.

## Prerequisites

- CMake 3.24+ and Ninja.
- Visual Studio 2022 Build Tools (MSVC) on Windows, or Clang/GCC on Linux and macOS.
- Python 3 for the glad generator and the source-pattern linter.
- Git. Dependencies are fetched at configure time.

| Dependency | Version |
|---|---|
| SDL3 | `release-3.4.16` |
| cgltf | `v1.15` |
| stb | `2c980bb5` |
| glm | `1.0.3` |
| Dear ImGui | `v1.92.9b` |
| glad | `v0.1.36` |
| GoogleTest | `v1.18.0` |
| CNL | `7b6172f3` |
| xxHash | `v0.8.4` |

## Presets

| Preset | Build type | Content |
|---|---|---|
| `dev` | RelWithDebInfo | Kernel, coupling, PCMF, demo, tests, benchmarks |
| `core` | RelWithDebInfo | Kernel and coupling only |
| `debug` | Debug | `dev` with debug info and assertions |
| `release` | Release | `dev` without debug info |

```bash
cmake --preset dev
cmake --build --preset dev
ctest --preset dev
```

## Batch entry point

```bat
Build\cbl.bat -Task all
Build\cbl.bat -Task build
Build\cbl.bat -Task test
Build\cbl.bat -Task gate
Build\cbl.bat -Task format -Fix
Build\cbl.bat -Task lint
Build\cbl.bat -Task artifacts
Build\cbl.bat -Task anim
Build\cbl.bat -Task clean
Build\cbl.bat -Task run -Mode physics --terrain slope
```

| Task | Action |
|---|---|
| `configure` | Configure the selected preset |
| `build` | Build the selected preset |
| `test` | Run CTest |
| `all` | Configure, build, and test |
| `gate` | clang-cl strict-warning build |
| `format` | clang-format check; `-Fix` rewrites |
| `lint` | Cross-platform source-pattern scan |
| `artifacts` | Reject tracked build outputs |
| `anim` | Run the demo self-check |
| `clean` | Remove `Build/out` |
| `run` | Build and launch the demo |

`Build\run-demo.bat` is the launcher. Without arguments it shows a menu. It passes `-Mode`,
`-Terrain`, `-Primitive`, `-Headless`, `-Check`, and unknown flags through to `CBLDemo`.

If GitHub is reachable only through a mirror, pass it once to the entry point:

```bat
Build\cbl.bat -Task all -Mirror https://ghproxy.net/https://github.com
```

The same value can be set for the session as `CBL_GIT_MIRROR`; `run-demo.bat` and `cbl.bat`
read it. A build with no configured preset configures first, then builds.

## Tests

```bash
ctest --test-dir Build/out/dev --output-on-failure
```

The current suite registers 38 entries. It covers the kernel, drive, contact, host adapter,
PCMF, coupling, the pure-physics probes, the runtime self-check, and the benchmarks. The demo
probes are grouped by behaviour. The contact audit has focused entries for flat walk, slope
walk, stairs walk, stairs jog, and lateral stairs; those entries gate `verdict=pass`, and the
lateral stairs entry also gates `kneeabove=0`.

`CBLDemoKneeContinuityStairsBackLeft` runs the backward-left walk on stairs and gates the
knee-plane continuity metrics (`kneestep`, `kneeswaps`) without claiming the whole contact
verdict for that clip.

Run one entry:

```bash
ctest --test-dir Build/out/dev -R CBLDemoContactAuditFlat --output-on-failure
Build/out/dev/Demo/CBLDemo.exe --mode physics --headless --frames 300 --terrain flat
```

## Benchmarks

```bash
Build/out/dev/Benchmarks/CBLKernelBench.exe --drive-only
Build/out/dev/Benchmarks/CBLKernelBench.exe --contact-only
Build/out/dev/Benchmarks/CBLKernelBench.exe --host-only
```

Benchmarks print `BENCH key=value` lines. They disable hard gates by default; pass
`--enforce-contact-gate` to fail above three times the P0 contact budget.

## Dependencies without network

The first configure clones the pinned dependencies. If GitHub is unreachable, point CMake at a
local checkout:

```bash
cmake --preset dev \
  -DFETCHCONTENT_SOURCE_DIR_SDL3=<path>/SDL \
  -DFETCHCONTENT_SOURCE_DIR_GOOGLETEST=<path>/googletest \
  -DFETCHCONTENT_SOURCE_DIR_CNL=<path>/cnl \
  -DFETCHCONTENT_SOURCE_DIR_XXHASH=<path>/xxHash
```

`Build\build.bat -SshGit` switches the dependency URLs to SSH.

## CI

`.github/workflows/ci.yml` runs:

| Job | Platform | Content |
|---|---|---|
| `tests` | Ubuntu, Windows | Configure, build, test; Windows also builds the demo |
| `cross-platform` | macOS | Periodic build and test |
| `format` | Ubuntu | Pinned clang-format check |
| `artifacts` | Ubuntu | Reject tracked build outputs |
| `sanitizers` | Ubuntu | ASan and UBSan on the kernel tests |

## Output

All generated files live under `Build/out/<preset>`. The directory is ignored by Git. The demo
writes session logs under `Build/out/logs/<timestamp>-<mode>`: `demo.log`, `input.log`, and
`ticks.csv`.
