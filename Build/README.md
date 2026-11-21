# Build

Build support for CBL. This directory contains the CMake modules, the Windows batch entry points, and all generated output.

The project entry files, `CMakeLists.txt` and `CMakePresets.json`, are at the repository root. CMake expects the source root to be the directory that contains the top-level project file, and preset discovery starts from the current directory.

| Location | Content |
|---|---|
| Repository root `CMakeLists.txt` / `CMakePresets.json` | Project entry and configuration variants |
| `Build/CMake/` | `CBLHelpers.cmake`, `CBLDependencies.cmake`, package templates, kernel constraint checks |
| `Build/lib/CblToolchain.bat` | Shared batch routines: toolchain discovery, non-interactive Git, network precheck |
| `Build/tools/ual_inventory.py` | UAL animation inventory generator |
| `Build/tools/lint_source_patterns.py` | Cross-platform source-pattern rules used by the `SourcePatterns` CTest entry |
| `Build/*.bat` | Build, gate, format, lint, and run entry points |
| `Build/out/<preset>/` | Generated output, ignored by Git |
| `Build/out/logs/` | Automatic demo session logs (`demo.log`, `input.log`, `ticks.csv`), ignored by Git |

## Quick start

Six scripts, each with one job:

| Script | Purpose |
|---|---|
| `run-demo.bat` | Launcher: menu, direct layer selection, headless demo and log self-check |
| `cbl.bat` | Single entry point for build, test, gates, format, lint, artifacts, and run |
| `build.bat` | Configure, build, and test with MSVC |
| `build-clang.bat` | clang-cl strict-warning gate |
| `format-check.bat` | clang-format check; `-Fix` rewrites files |
| `lint-source-patterns.bat` | Source-pattern entry point for `tools/lint_source_patterns.py` |

```bat
rem Most common: double-click for the menu
Build\run-demo.bat

rem Or select a layer directly
Build\run-demo.bat -Mode fused
Build\run-demo.bat -Mode physics -Terrain stairs
Build\run-demo.bat -Mode physics -Headless -Primitive 2
Build\run-demo.bat -Mode animation --preset 1
Build\run-demo.bat -Mode capsule
Build\run-demo.bat -Check                 rem smoke + retarget + log self-test + capture
```

Build and gates:

```bat
Build\cbl.bat -Task all
Build\cbl.bat -Task gate
Build\cbl.bat -Task format -Fix
Build\cbl.bat -Task lint
Build\cbl.bat -Task artifacts   rem reject tracked build outputs
Build\cbl.bat -Task anim        rem same as run-demo.bat -Check (includes the log self-test)
Build\cbl.bat -Task run -Mode fused
Build\cbl.bat -Task run -Mode physics --terrain stairs
Build\cbl.bat -Task run -Mode animation --preset 1
Build\cbl.bat -Task run -Mode capsule
```

## Batch conventions

- Entry points are native Windows `.bat` files. They do not use PowerShell execution policy and do not require `pwsh`.
- Batch files are checked out as CRLF by `.gitattributes`. The content is UTF-8 without a BOM, and `chcp 65001` sets the console to UTF-8.
- Arguments use the `-Name value` form. `-NoPause` disables the final wait. Unrecognized arguments pass through to the demo, for example `--frames 600`.
- `lib/CblToolchain.bat` holds shared routines called as `call ... :FunctionName`. It deliberately does not call `setlocal`, because the toolchain environment must remain in the caller's scope.
- The source-pattern rules live in the cross-platform `tools/lint_source_patterns.py`, which also runs as the CTest `SourcePatterns` entry on Linux and macOS. `lint-source-patterns.bat` and `cbl.bat -Task lint` are Windows entry points that resolve Python through `CBL_PYTHON`, then `python`, then `py -3`.

When launched with no arguments, a script pauses at the end so error messages do not disappear with the window. With `-NoPause` or any argument, it does not wait, so automation is unaffected.

## Manual CMake

From the repository root:

```bash
cmake --preset dev
cmake --build --preset dev
ctest --preset dev
```

Generated directories: `Build/out/dev`, `Build/out/debug`, and `Build/out/release`.

## First configure and network

The first configure fetches SDL3, glm, cgltf, stb, Dear ImGui, glad, GoogleTest, CNL, and xxHash. If HTTPS to GitHub is reset, configure with:

```bat
Build\build.bat -Action All -SshGit
```

When the dependencies are already cached and only an offline configure is needed:

```bash
cmake --preset dev -DFETCHCONTENT_FULLY_DISCONNECTED=ON
```
