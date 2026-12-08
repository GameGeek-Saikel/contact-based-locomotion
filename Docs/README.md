# Documentation

CBL is a deterministic contact-impulse locomotion system. The supported product is the
pure-physics demo in `Demo`; the Parameter Studio in `Tools` authors its drive rows. The
kernel in `Cbl` is engine-agnostic. The fused and animation layers build and start, but they
are experimental and are not part of the acceptance suite.

## Start here

| Goal | Read |
|---|---|
| Build, test, or run the demo | [Build](Reference/Build.md) |
| Understand the whole system | [System overview](Architecture/Overview.md) |
| Work on the kernel or drive model | [Kernel](Architecture/Kernel.md), [Drive](Architecture/Drive.md) |
| Work on the supported demo | [Pure physics](Architecture/PurePhysics.md) |
| Analyze or author clips | [Studio](Architecture/Studio.md) |
| Read or write TOML and banks | [Data formats](Reference/DataFormats.md) |
| Check a term | [Glossary](Reference/Glossary.md) |
| Read the architecture paper | [Paper](Paper/README.md) |

## Reference set

| Document | Content |
|---|---|
| [System overview](Architecture/Overview.md) | Layers, ownership, data model, tick order, and boundaries |
| [Kernel](Architecture/Kernel.md) | Quantized state, contact budget, cone, drive step, and energy |
| [Drive](Architecture/Drive.md) | Rows, bank, directive, plants, curve, brake, and support |
| [Pure physics](Architecture/PurePhysics.md) | Clip analysis, grounding, knee plane, terrain, and display |
| [Studio](Architecture/Studio.md) | Analysis, generation, preview, and export |
| [Data formats](Reference/DataFormats.md) | Profile, project config, drive bank, and analysis dump |
| [Build](Reference/Build.md) | Presets, entry points, tests, benchmarks, and CI |
| [Performance](Reference/Performance.md) | Current budgets, measurements, and optimization rules |
| [Glossary](Reference/Glossary.md) | Terms used by the code and the paper |

## Status

| Surface | State | Scope |
|---|---|---|
| Kernel and coupling | Supported | Fixed-point drive, contact budget, cone, transition brake, energy ledger, replay hash |
| Demo, pure physics | Supported | One UAL clip at a time on flat, slope, stairs, and course terrain |
| Parameter Studio | Supported | Import, analyze, author, bake, preview, and export |
| Demo, fused and animation | Experimental | Shared binary; not an acceptance surface |

## Conventions

- Every page describes the current tree.
- Names of channels, writers, and budgets are explicit.
- Units are SI; fixed-point quanta are named where they matter.
- A performance number names its workload and host. A behavioral claim names its code path or
  test.
