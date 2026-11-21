# Dependencies

Third-party whitelist and reuse rules for CBL.

This page covers code dependencies. It does not cover borrowed motion techniques such as Motion Matching, inertialization, foot lock, or ground rebase; those are published methods implemented in `Demo/Reference/Animation` and are listed in [Borrowed components](BorrowedComponents.md). A source citation is not a contribution claim.

## Kernel whitelist

| Dependency | Use | Version | License | Form |
|---|---|---|---|---|
| C++ standard library | `std::ratio`, `<bit>`, `std::gcd`, `numeric_limits` | C++20 | Compiler runtime | Headers |
| CNL | Scaled integers and quantized arithmetic | `7b6172f3d657` | Boost 1.0 | Header-only, fetched at configure time |
| xxHash | XXH64 state hashing | `v0.8.4` | BSD-2-Clause | Single header, fetched at configure time |

The repository pins each repository address and tag. `FetchContent` downloads the source into the build tree. The configure-time check `cbl_add_kernel_constraint_check` verifies the kernel link closure.

## Demo and test dependencies

| Component | Version | License | Use |
|---|---|---|---|
| SDL3 | `release-3.4.16` | Zlib | Window, input, OpenGL context |
| glm | `1.0.3` | MIT | Vectors, matrices, quaternions |
| cgltf | `1.15` | MIT | glTF 2.0 |
| stb | `2c980bb` | MIT or Unlicense | PNG output |
| glad | `v0.1.36` | MIT or Apache-2.0 | OpenGL loader generation |
| Dear ImGui | `1.92.9b` | MIT | Debug HUD |
| GoogleTest | `1.18.0` | BSD-3-Clause | Unit tests |
| Universal Animation Library | - | CC0 1.0 | Character model and animations |

Demo and test dependencies compile into their targets. Kernel test targets pass the configure-time dependency check.

## Animation runtime

`Demo/Reference/Animation/` depends only on the C++20 standard library. It does not depend on glm, SDL, or the kernel. `Demo/Reference/Bridge/MotionCoupling` depends only on `Demo/Reference/Animation/Types.h` and the read-only contracts in `Cbl/Coupling`. No third-party dependency is added.

## Reuse order

1. C++20 standard library.
2. Whitelisted third-party libraries.
3. Reference implementations: rewrite the algorithm and cite the source.
4. In-house code: record the reason and the test.

## In-house components

These are the parts CBL owns. They are not a claim that the underlying physical or numerical primitives were invented here; the locomotion-specific formulation, layout, and tests are repository-defined.

| Component | Reason | Test |
|---|---|---|
| CanonicalState fields and quanta | The specification separates speed from direction; the layout is repository-defined | 48-byte layout assertions, golden vectors |
| Error-feedback residual | The integration policy is a kernel algorithm | Dead zone, bias, replay |
| State hash field order | The library provides XXH64; the field order is repository-defined | Little-endian byte round trip |
| Replay frame format | Fixed 24-byte layout, explicit little-endian | Byte round trip |
| Integer direction normalization | Bit-exact reproduction of the fixed-point path | Magnitude error at most 2 quanta |
| Fixed-point working arithmetic | 64-bit closure; CNL 128-bit types are replaced on the MSVC path | Rounding, saturation, overflow |

## Change process

1. Add a row to the dependency table: use, version, license, form.
2. Update `Build/CMake/CBLDependencies.cmake`.
3. Pass the configure-time check.
4. Run `CBLKernelTests` and the dependency-defect cases.
