# Build gates

The gates between a change and the repository, with the command that runs each one.

The local entry points and the CI jobs run these gates.

`CMakeLists.txt` and `CMakePresets.json` sit at the repository root. `Build/` holds the shared CMake
modules, the batch entry points, and generated output under `Build/out/`.

## Commands

| Gate | Command | Standard |
|---|---|---|
| MSVC build and test | `Build\cbl.bat -Task all` | MSVC `/W4` and `/WX` |
| clang-cl build and test | `Build\cbl.bat -Task gate` | clang-cl with the GNU strict warning set |
| Format | `Build\cbl.bat -Task format` | clang-format 23.1.2 |
| Source patterns | `Build\cbl.bat -Task lint` | `NoDiscardVoid` and `DeadConstants` |
| Sanitizers | CI `sanitizers` job | AddressSanitizer and UndefinedBehaviorSanitizer |
| Build artifacts | `Build\cbl.bat -Task artifacts` | No tracked binaries |

`Build\cbl.bat` dispatches to `Build\build.bat -Action All`, `Build\build-clang.bat -Action All`,
`Build\format-check.bat`, and `Build\lint-source-patterns.bat`.

## Presets

Run from the repository root: `cmake --preset dev`, `cmake --build --preset dev`, `ctest --preset dev`.
Presets are `dev` (RelWithDebInfo), `debug`, and `release`; output goes to `Build/out/<preset>`.

## Compilers

The MSVC gate applies `/W4 /permissive- /utf-8 /Zc:__cplusplus`. When `CBL_WARNINGS_AS_ERRORS` is on,
which is the default, it also applies `/WX`.

`Build\build-clang.bat` uses the LLVM installation selected by `-ClangRoot` or `CBL_CLANG_ROOT`. The
local baseline is LLVM 23.1.2, the same toolchain as the format gate. It configures the Demo, the tests,
and the benchmarks with `CBL_BUILD_DEMO=ON`, `CBL_BUILD_TESTS=ON`, `CBL_BUILD_BENCH=ON`, and
`CBL_WARNINGS_AS_ERRORS=ON`, against this warning set:

```text
-Xclang -Wall -Wextra -Wpedantic -Wunused-const-variable -Wignored-attributes
-Wattributes -Wtautological-compare -Wtype-limits
```

`-Xclang -Wall` is required because the clang-cl driver maps `-Wall` to `/Wall`, which enables far more
warnings than GNU `-Wall`. `-Wtype-limits` is a GCC spelling that clang maps to
`-Wtautological-type-limit-compare`; neither GNU `-Wall` nor `-Wextra` enables it.

Do not put `-Werror` in the global flags: CMake compiler feature probes treat a warning failure as a
failed probe. The gate adds `/WX` per target through `CBL_WARNINGS_AS_ERRORS`.

## Format

The authoritative configuration is `.clang-format` at the repository root. The local baseline is
clang-format 23.1.2; CI installs 23.1.1 because PyPI has no 23.1.2 package, and the two produce the
same output for the checked set. Re-check the set when files are added.

The checked file set is defined in three places that must stay in sync: `Build\format-check.bat`,
`Build\tools\lint_source_patterns.py`, and the `format` job in `.github/workflows/ci.yml`. Checked
directories: `Cbl`, `Demo`, `Test`, and `Benchmarks`; the CI job also names `Animation` and `Bridge` and
skips a root that does not exist. Checked extensions: `.h`, `.hpp`, `.cpp`, and `.c`.
`Build\format-check.bat -Fix` rewrites files in place.

## Source patterns

`Build\tools\lint_source_patterns.py` implements the rules; `Build\lint-source-patterns.bat` and
`Build\cbl.bat -Task lint` are the Windows entry points. The script runs on CTest as `SourcePatterns`,
so Linux and macOS run the same checks.

| Rule | Rejects |
|---|---|
| `NoDiscardVoid` | `[[nodiscard]]` on a `void` return type |
| `DeadConstants` | A `constexpr` constant that is never used in the tree |

Both rules accept an inline `CBL-ALLOW:` comment or an `-Allow` regex. `DeadConstants` reports a
constant that is unused in its own file but referenced elsewhere as informational, unless you pass
`-IncludeSameFileOnly`. Any reported violation exits with code 1.

The scan implements two rules. The no-setpoint rule of [Drive numbers](../Architecture/DriveNumbers.md) (G9) is not
part of this scan, so a kernel symbol that names a setpoint still compiles today.

## Sanitizers

The CI `sanitizers` job configures Debug with the full test set, builds, and runs CTest:

```text
-fsanitize=address,undefined -fno-omit-frame-pointer -g
-DCMAKE_BUILD_TYPE=Debug -DCBL_BUILD_DEMO=OFF -DCBL_BUILD_TESTS=ON
```

The linker receives the same sanitizer flags. The job skips the benchmarks because instrumentation
distorts timing; the `tests` job compiles and smoke-runs them. That job also asserts that the adapter,
the acceptance suite, and the benchmark entries are registered, then runs the fixed-point golden
vectors on each platform.

## What the gates do not cover

Performance is not a gate: the benchmark entries print and pass, and only `--enforce-contact-gate`
makes a contact-load reading fail. The drive conformance gates G1 to G10 of
[Drive numbers](../Architecture/DriveNumbers.md) have no fixture yet: the drive model runs and is unit-tested, but
the gate harness is not in the tree.

## Notes

| Topic | Handling |
|---|---|
| C compilation units | Use a separate target with C flags; C++ flags on a C unit trigger MSVC D9002 |
| `ctest` from a preset | Run `ctest --preset dev` from the repository root, or use the `ctest` shipped with CMake |
| Header self-containment | Enable `CBL_CHECK_HEADER_SELF_CONTAINMENT` to compile a probe source for each public header |
| `clang-format` drift | Pin 23.1.2 locally; a different build produces a different layout |
