# Documentation

CBL separates displacement, pose, and the contract between them. The documentation is organized by layer and topic.
Start with [Overview](Architecture/Overview.md) for the layers, the data model, and the tick, then
[Drive model](Architecture/DriveModel.md) for the drive channel.

## Architecture

| Document | Content |
|---|---|
| [Architecture index](Architecture/README.md) | Section index |
| [Positioning](Architecture/Positioning.md) | The claim: displacement as a result of authored contact impulses |
| [Overview](Architecture/Overview.md) | Three layers, one data model, the tick, and the design rules |
| [Drive model](Architecture/DriveModel.md) | The row, the directive, the plant, the signed curve, the transition brake, the cone, and the energy ledger |
| [Drive numbers](Architecture/DriveNumbers.md) | Derivations, worked tables, and conformance gates |
| [Kernel](Architecture/Kernel.md) | Authority, contact and load, the cone, collision, accounted channels |
| [Frame pipeline](Architecture/FramePipeline.md) | The normative tick, frequencies, latency, replay, degradation |
| [Claim boundary](Architecture/ClaimBoundary.md) | Physical versus accounted channels, ledgers, determinism, host trust |
| [Coupling](Architecture/Coupling.md) | Contract ownership, the directive slot, prediction, correction |
| [Motion contract](Architecture/Contract.md) | Directive, resolved row, plant, query, report, capacities |
| [Latency](Architecture/Latency.md) | Predictor and corrector, contact states, debt, holes |
| [Phase model](Architecture/PhaseModel.md) | Phase domain, patterns, rate, cadence clamp |
| [Contact plan](Architecture/ContactPlan.md) | Footholds, support schedule, draft, commit, lease |
| [Animation](Architecture/Animation.md) | The PCMF layer: inputs, field and solve, force feedback, report |
| [Motion adaptation](Architecture/MotionAdaptation.md) | The full PCMF specification |
| [PCMF acceptance gates](Architecture/AnimationSystemReview.md) | Data, performance, authority, force, terrain, determinism gates |
| [Field asset](Architecture/FieldAsset.md) | Field binary format, patterns, coverage, hot reload |
| [Conformance status](Architecture/Status.md) | The implementation dashboard; not normative |

## Reference

| Document | Content |
|---|---|
| [Locomotion profile](Reference/LocomotionProfile.md) | The designer contract: per-animation contact rows |
| [Project config](Reference/ProjectConfig.md) | Character, world, analysis, and the animation/part binding |
| [Drive bank](Reference/LdfSchema.md) | The baked per-animation bank: header, rows, curve samples, validation |
| [Numeric model](Reference/NumericModel.md) | Quanta, fixed point, the row counter, the energy ledger, error bounds |
| [Kernel architecture](Reference/KernelArchitecture.md) | Modules, dependency rules, tick files, invariants |
| [C ABI](Reference/CAbi.md) | The stable C surface: bank, directive, step, hash, input merge |
| [Host integration](Reference/HostIntegration.md) | What a host provides and must never do |
| [Performance budget](Reference/PerformanceBudget.md) | Metrics, budgets, measured ranges, planning references |
| [ECS contract](Reference/EcsContract.md) | Component and system identities, access sets, order keys |
| [Glossary](Reference/Glossary.md) | Terms and abbreviations |
| [Dependencies](Reference/Dependencies.md) | Third-party whitelist and reuse rules |
| [Borrowed components](Reference/BorrowedComponents.md) | What is borrowed for the demo and never claimed |
| [Build gates](Reference/BuildGates.md) | Compiler, format, source-pattern, sanitizer gates |

## Implementation

| Document | Content |
|---|---|
| [Implementation](Implementation/README.md) | Build, test, and integration entry points |
| [Demo](Implementation/Demo.md) | Run, controls, parameters, outputs |
| [Demo architecture](Implementation/DemoArchitecture.md) | One demo, three layers, single-tick order |
| [Debug UI](Implementation/DebugUi.md) | HUD, panels, readouts, and shortcuts |
| [PCMF layer](Implementation/PcmfLayer.md) | The PCMF as a layer, what it may and may not write |
| [PCMF preview](Implementation/PcmfPreview.md) | The PCMF-only preview |

## Testing

| Document | Content |
|---|---|
| [Testing](Testing/README.md) | Targets, commands, acceptance, drive conformance gates |
| [Physics Lab](Testing/PhysicsLab.md) | The headless physics CLI |

## Animation production

| Document | Content |
|---|---|
| [Locomotion production](Animation/LocomotionProduction.md) | Authoring brief, skeleton measurements, stride calibration |
| [Transition matrix](Animation/TransitionMatrix.md) | Transition classes, priority, naming, contact rules |
| [UAL asset map](Animation/UALAssetMap.md) | Clip coverage, direction sets, transitions |

## Paper

| Document | Content |
|---|---|
| [Paper](Paper/README.md) | The architecture and kernel model, English and Chinese |

## Conventions

- Headings are sentence case, and every page opens with one sentence that says what it is for.
- Write in the present tense and the active voice. Name the actor when ownership matters.
- The specification pages are normative; [Status](Architecture/Status.md) is the only implementation dashboard. A specification page does not claim a test result without a named fixture.
- Link to the owning document instead of repeating its tables. Put types, fields, units, and flags in backticks.
- The designer contract is normative as written: no page adds a parameter to it.
- The current architecture is the only architecture.
