# Documentation

CBL is a contact-impulse locomotion architecture. The supported product is the pure-physics
showcase in `Demo`, with the Parameter Studio in `Tools` as its authoring and analysis
surface. The kernel is engine-agnostic and the fused and animation layers are experimental.

| Document | Content |
|---|---|
| [Architecture overview](Architecture/Overview.md) | Layers, ownership, data model, and tick order |
| [Kernel](Architecture/Kernel.md) | Quantized state, contact solve, drive step, collision, and energy |
| [Drive model](Architecture/Drive.md) | Contact rows, directive, plants, signed curve, cone, and brake |
| [Pure physics](Architecture/PurePhysics.md) | The supported demo: clip analysis, grounding, terrain, and display |
| [Studio](Architecture/Studio.md) | Analysis, generation, preview, and export in the Parameter Studio |
| [Data formats](Reference/DataFormats.md) | Profile, project config, binding, tuning, and drive bank |
| [Build](Reference/Build.md) | Presets, batch entry points, tests, benchmarks, and CI |
| [Performance](Reference/Performance.md) | Budgets, measured results, and optimization rules |
| [Glossary](Reference/Glossary.md) | Terms used across the code and the paper |
| [Paper](Paper/README.md) | The architecture paper in English and Chinese |

## Conventions

- Every page describes the current tree. There is no compatibility layer and no version history.
- The present tense and the active voice. Name the writer of every channel.
- Units are SI. Fixed-point quanta are named explicitly.
- A claim without a named code path or a named test is marked as a design target.