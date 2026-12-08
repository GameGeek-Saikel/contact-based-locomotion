# Build

Build support for CBL. The project entry files, `CMakeLists.txt` and `CMakePresets.json`, are at
the repository root. Generated output stays under `Build/out` and is ignored by Git.

| Location | Content |
|---|---|
| `Build/CMake/` | `CBLHelpers.cmake`, `CBLDependencies.cmake`, package templates, kernel checks |
| `Build/lib/CblToolchain.bat` | Toolchain discovery, non-interactive Git, network precheck |
| `Build/tools/lint_source_patterns.py` | Cross-platform source-pattern scan |
| `Build/*.bat` | Build, gate, format, lint, and run entry points |
| `Build/out/<preset>/` | Generated output |

## Quick start

| Script | Purpose |
|---|---|
| `run-demo.bat` | Launcher: menu, direct layer selection, headless self-check |
| `cbl.bat` | Single entry point for configure, build, test, gate, format, lint, artifacts, anim, clean, run |
| `build.bat` | Configure, build, and test with MSVC |
| `build-clang.bat` | clang-cl strict-warning gate |
| `format-check.bat` | clang-format check; `-Fix` rewrites |
| `lint-source-patterns.bat` | Source-pattern entry point |

```bat
Build\cbl.bat -Task all
Build\cbl.bat -Task run -Mode physics --terrain slope
Build\run-demo.bat -Check
```

Allowed tasks: `configure`, `build`, `test`, `all`, `gate`, `format`, `lint`, `artifacts`,
`anim`, `clean`, `run`. Allowed presets: `dev`, `debug`, `release`.

## Manual CMake

```bash
cmake --preset dev
cmake --build --preset dev
ctest --preset dev
```

## Dependencies

The first configure fetches SDL3, cgltf, stb, glm, Dear ImGui, glad, GoogleTest, CNL, and
xxHash at the pinned versions in `CMakeLists.txt`. If GitHub is unreachable, use
`-SshGit`, or point CMake at local checkouts with
`-DFETCHCONTENT_SOURCE_DIR_<NAME>=<path>`.

A dependency mirror is also supported:

```bat
Build\cbl.bat -Task all -Mirror https://ghproxy.net/https://github.com
```

`CBL_GIT_MIRROR` sets the same value for the session.

## Batch conventions

- Entry points are native Windows `.bat` files. They do not require PowerShell.
- Files are checked out as CRLF by `.gitattributes`.
- Arguments use `-Name value`. `-NoPause` disables the final wait; unknown arguments pass
  through to the demo.
- `lib/CblToolchain.bat` holds shared routines and deliberately does not call `setlocal`.