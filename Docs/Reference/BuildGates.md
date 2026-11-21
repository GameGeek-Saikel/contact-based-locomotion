# Build gates

`CMakeLists.txt` and `CMakePresets.json` are at the repository root. `Build/` holds the shared CMake modules, the batch entry points, and generated output under `Build/out/`.

## Commands

| Gate | Command | Standard |
|---|---|---|
| MSVC build and test | `Build\build.bat -Action All` | MSVC `/W4` and `/WX` |
| clang-cl build and test | `Build\build-clang.bat -Action All` | clang-cl with the GNU strict warning set |
| Format | `Build\format-check.bat` | clang-format 23.1.2 |
| Source patterns | `Build\lint-source-patterns.bat` | `NoDiscardVoid` and `DeadConstants` |
| Sanitizers | CI `sanitizers` job | AddressSanitizer and UndefinedBehaviorSanitizer |
| Build artifacts | `Build\cbl.bat -Task artifacts` | No tracked binaries |

The MSVC gate applies `/W4 /permissive- /utf-8 /Zc:__cplusplus`. When `CBL_WARNINGS_AS_ERRORS` is on, it also applies `/WX`.

## CMake presets

Presets live at the repository root. Run them from the root:

```bash
cmake --preset dev
cmake --build --preset dev
ctest --preset dev
```

Presets: `dev` (RelWithDebInfo), `debug`, and `release`. Output goes to `Build/out/<preset>`.

## clang-cl gate

`Build\build-clang.bat` uses the LLVM installation selected by `-ClangRoot` or `CBL_CLANG_ROOT`. The local baseline is LLVM 23.1.2, the same toolchain as the format gate.

The gate configures the Demo, tests, and benchmarks:

```text
-DCBL_BUILD_DEMO=ON -DCBL_BUILD_TESTS=ON -DCBL_BUILD_BENCH=ON
```

GNU strict warning set:

```text
-Xclang -Wall -Wextra -Wpedantic -Wunused-const-variable -Wignored-attributes
-Wattributes -Wtautological-compare -Wtype-limits
```

`-Xclang -Wall` is required because the clang-cl driver maps `-Wall` to `/Wall`, which enables far more warnings than GNU `-Wall`. `-Wtype-limits` is a GCC spelling that clang maps to `-Wtautological-type-limit-compare`; neither GNU `-Wall` nor `-Wextra` enables it.

Do not put `-Werror` in the global flags. CMake compiler feature probes treat a warning failure as a failed probe. The gate adds `/WX` per target through `CBL_WARNINGS_AS_ERRORS`.

The Demo is compiled by this gate. Runtime coverage comes from the MSVC gate and the CI Windows job.

## Format gate

The authoritative configuration is `.clang-format` at the repository root. The local baseline is clang-format 23.1.2. CI installs 23.1.1 because PyPI has no 23.1.2 package. Both versions are pinned so each environment is reproducible. Re-check the output when the checked file set changes.

The checked file set is defined in three places that must stay in sync:

- `Build\format-check.bat`
- `Build\tools\lint_source_patterns.py`
- The `format` job in `.github/workflows/ci.yml`

Checked directories: `Cbl`, `Demo`, `Test`, and `Benchmarks` (`Demo/Reference` is included through `Demo`). Checked extensions: `.h`, `.hpp`, `.cpp`, and `.c`.

Run `Build\format-check.bat -Fix` to format files in place.

## Source-pattern gate

`Build\tools\lint_source_patterns.py` implements the rules; `Build\lint-source-patterns.bat` and `Build\cbl.bat -Task lint` are Windows entry points. The script runs on CTest as `SourcePatterns`, so Linux and macOS run the same checks.

| Rule | Rejects |
|---|---|
| `NoDiscardVoid` | `[[nodiscard]]` on a `void` return type |
| `DeadConstants` | A `constexpr` constant that is never used in the tree |

Both rules accept an inline `CBL-ALLOW:` comment or a `-Allow` regex. `DeadConstants` reports constants that are unused in their own file but referenced elsewhere as informational unless you pass `-IncludeSameFileOnly`. Any reported violation exits with code 1.

## Sanitizers

The CI `sanitizers` job builds the kernel tests in Debug:

```text
-fsanitize=address,undefined -fno-omit-frame-pointer -g
-DCMAKE_BUILD_TYPE=Debug -DCBL_BUILD_DEMO=OFF -DCBL_BUILD_TESTS=ON
```

The linker receives the same sanitizer flags. The job does not run benchmarks because instrumentation distorts timing.

## Notes

| Topic | Handling |
|---|---|
| C compilation units | Use a separate target with C flags; C++ flags on a C unit trigger MSVC D9002 |
| `ctest` from a preset | Run `ctest --preset dev` from the repository root, or use the `ctest` shipped with CMake |
| Header self-containment | Enable `CBL_CHECK_HEADER_SELF_CONTAINMENT` to compile a probe source for each public header |
| `clang-format` drift | Pin 23.1.2 locally; different versions produce different layouts |
