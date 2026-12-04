# Dependencies

The third-party whitelist: what the kernel and the demo may use, why each is allowed, and the rule that
closes the set.

The whitelist is enforced at configure time and by the `KernelConstraints` test.

## Kernel whitelist

| Dependency | Pinned release | License | Use | Why it is allowed |
|---|---|---|---|---|
| C++20 standard library | compiler runtime | runtime | `<bit>`, `<ratio>`, `<numeric>`, fixed-width integers | The language baseline; it adds no artifact and no license obligation beyond the toolchain |
| CNL | `7b6172f3d657` | Boost 1.0 | Scaled integers, quantized arithmetic | Exact-width fixed point with 128-bit intermediates, header only, no allocation |
| xxHash | `0.8.4` | BSD-2-Clause | XXH64 state and snapshot hashing | One stable, seedable 64-bit hash; `std::hash` is not stable across runs and is banned in the kernel |

The kernel's link closure is exactly `CBLKernelSettings` -> `CBL::Cnl` and `CBL::XxHash`.
`cbl_add_kernel_constraint_check` walks `INTERFACE_LINK_LIBRARIES` and fails the configure step on any
other target, so a dependency added to the settings target cannot slip through. The `KernelConstraints`
test rejects forbidden math and time sources, non-standard extensions, `glm` and `<iostream>` includes,
and missing file headers; `Test/Framework/KernelDependencyTest.cpp` fails at compile time if an engine
or graphics header reaches the kernel test binary.

Both sources are fetched at configure time and pinned by tag or commit. The repository does not vendor
upstream code, so an upgrade changes an address and a tag in `Build/CMake/CBLDependencies.cmake`.

## Demo and test dependencies

| Component | Pinned release | License | Use |
|---|---|---|---|
| SDL3 | `release-3.4.16` | Zlib | Window, input, OpenGL context |
| glm | `1.0.3` | MIT | Vectors, matrices, quaternions |
| cgltf | `1.15` | MIT | glTF 2.0 |
| stb | `2c980bb` | MIT or Unlicense | PNG output |
| glad | `0.1.36` | MIT or Apache-2.0 | OpenGL loader generation |
| Dear ImGui | `1.92.9b` | MIT | Debug HUD |
| GoogleTest | `1.18.0` | BSD-3-Clause | Unit tests |
| Universal Animation Library | - | CC0 1.0 | Character model and clips |

These build into the demo and test targets only. They never enter the kernel link closure. The animation
runtime under `Demo/Reference/Animation` uses the C++20 standard library alone, and the bridge depends
only on the animation types and the read-only coupling contracts. A source citation is not a
contribution claim; see [Borrowed components](BorrowedComponents.md).

## No new dependency

The whitelist is closed. Adding a dependency is a design change, not a build tweak, and it follows the
reuse order before it reaches the table:

1. The C++20 standard library.
2. A whitelisted library.
3. A published method: rewrite the algorithm and cite the source.
4. In-house code: record the reason and the test.

A new dependency then needs a table row, a change to `Build/CMake/CBLDependencies.cmake`, the
configure-time check, and `CBLKernelTests` with the dependency-defect cases. A demo dependency that
leaks into the kernel fails the configure-time link check; a kernel header that reaches for an engine
API fails `KernelConstraints`.
