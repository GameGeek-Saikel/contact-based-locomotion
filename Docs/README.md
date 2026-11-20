# Documentation

CBL documentation is organized by layer and topic. Start with the [positioning statement](Architecture/Positioning.md) for the claim boundary, then the [architecture overview](Architecture/Overview.md). For a runnable example, see the [Demo](Implementation/Demo.md).

## Architecture

| Document | Content |
|---|---|
| [Architecture index](Architecture/README.md) | Section index |
| [Positioning](Architecture/Positioning.md) | Target architecture, claim boundary, contact programs, morphology, PCMF |
| [Overview](Architecture/Overview.md) | Three layers, ownership, tick data flow |
| [Kernel](Architecture/Kernel.md) | Kernel responsibilities, prescribed-velocity stance, guarantees, coupling interface |
| [Animation](Architecture/Animation.md) | PCMF animation layer: inputs, field/solve, force feedback, report |
| [Coupling](Architecture/Coupling.md) | Contracts, timeline, authority, root-motion ledger |
| [Frame pipeline](Architecture/FramePipeline.md) | Tick order, rates, fallback, replay |
| [Latency](Architecture/Latency.md) | Predictor-corrector with plan/phase validity, impulse cap/debt, transitions |
| [Claim boundary](Architecture/ClaimBoundary.md) | Physical horizontal/contact vs accounted height/facing/collision |
| [Phase model](Architecture/PhaseModel.md) | Phase domain, patterns, windows, events/conflicts |
| [Contact plan](Architecture/ContactPlan.md) | Footholds, support schedule, failure/fallback |
| [Contract v2](Architecture/ContractV2.md) | Fields, units, capacities, validation, pose transport, determinism, modes/network |
| [Field asset](Architecture/FieldAsset.md) | Field binary format, contact patterns, coverage, hot reload |
| [Status matrix](Architecture/Status.md) | Canonical status matrix for the architecture |
| [Improvement backlog](Architecture/ImprovementBacklog.md) | Open architecture issues with closure conditions |
| [Motion adaptation](Architecture/MotionAdaptation.md) | Full PCMF specification: representation, equations, data, performance, validation |
| [PCMF acceptance gates](Architecture/AnimationSystemReview.md) | Data, performance, authority, force, terrain, and determinism gates |
| [Foot slip metric](Architecture/SlipMetric.md) | Absolute anchor slip: definition, lifecycle, gate, acceptance |

## Implementation

| Document | Content |
|---|---|
| [Implementation](Implementation/README.md) | Build, test, integration |
| [Animation runtime](Implementation/AnimationRuntime.md) | Reference Motion Matching backend (borrowed; not the target architecture) |
| [Demo](Implementation/Demo.md) | Run, controls, parameters, debug overlays |
| [Demo architecture](Implementation/DemoArchitecture.md) | One Demo, fused mode and two subsets, displacement layer, single-tick order |
| [Debug UI](Implementation/DebugUi.md) | Four-page ImGui panel, shortcuts, per-clip per-leg force overrides, performance and physics readouts |

## Testing

| Document | Content |
|---|---|
| [Testing](Testing/README.md) | Test commands, targets, acceptance |
| [Animation Lab](Testing/AnimationLab.md) | Reference Motion Matching test scene (borrowed baseline) |
| [Physics Lab](Testing/PhysicsLab.md) | Headless physics CLI, state hashes, tests |

## Research

| Document | Content |
|---|---|
| [Research index](Research/README.md) | Section index |
| [Motion Matching and LMM](Research/motion-matching.md) | Algorithms, industry implementations, LMM |
| [Animation engineering](Research/animation-engineering.md) | Code and data displacement, foot lock, inertialization |
| [AAA locomotion and Motion Matching](Research/aaa-locomotion-and-mm.md) | AAA direction sets, Lyra conventions, Motion Matching data requirements and acceptance gates |
| [Animation industry bugs](Research/animation-industry-bugs.md) | Stairs, strafing, prediction, transitions, collision, public bug reports |
| [Grounding and slopes](Research/grounding-and-slopes.md) | Industry primitives and embed-then-lift rebasing |

## Reference

| Document | Content |
|---|---|
| [Build gates](Reference/BuildGates.md) | Compiler, format, source-pattern, and sanitizer gates |
| [Borrowed components](Reference/BorrowedComponents.md) | Motion Matching, controller, foot IK/grounding, assets: what is borrowed and not claimed |
| [C ABI](Reference/CAbi.md) | Stable C binary interface |
| [Dependencies](Reference/Dependencies.md) | Third-party whitelist and reuse rules |
| [ECS contract](Reference/EcsContract.md) | Component and system contracts |
| [Glossary](Reference/Glossary.md) | Terms and abbreviations |
| [Host integration](Reference/HostIntegration.md) | Host deliverables and integration steps |
| [Kernel architecture](Reference/KernelArchitecture.md) | Kernel modules, dependencies, tick stages |
| [LDF schema](Reference/LdfSchema.md) | Locomotion patterns, turns, impulse profiles, media |
| [Numeric model](Reference/NumericModel.md) | Quantization, representation, error bounds, update rates |
| [Performance budget](Reference/PerformanceBudget.md) | Metrics, budgets, measured ranges |

## Animation production

| Document | Content |
|---|---|
| [Locomotion production](Animation/LocomotionProduction.md) | Clean-room authoring brief, skeleton measurements, stride calibration |
| [Transition matrix](Animation/TransitionMatrix.md) | Transition classes, priority, naming, contact rules |
| [UAL asset map](Animation/UALAssetMap.md) | UAL1 and UAL2 clip coverage, direction sets, transitions |

## Documentation conventions

- Use sentence case for headings and a one-line purpose statement after the page title.
- Write in the present tense and active voice. Name the actor when ownership matters; avoid "we" in reference text.
- Keep one claim per sentence and label it as implemented, specified, or borrowed. [Status](Architecture/Status.md) is the canonical status matrix; local summaries must not contradict it.
- Link to the owning document instead of repeating its tables or rules. Use relative links with descriptive labels.
- Put code paths, types, fields, and units in backticks. Define an abbreviation at its first use.
- Cite external methods and engine behavior in the research notes. Do not present a borrowed technique as a CBL contribution.
- Keep documents short. If a section only restates another page, replace it with a link.

## Paper

| Document | Content |
|---|---|
| [Paper](Paper/README.md) | CBL architecture paper: kernel, PCMF, coupling, validation, build notes |

LaTeX sources: `Docs/Paper/cbl-kernel-en.tex` (pdfLaTeX or LuaLaTeX) and `Docs/Paper/cbl-kernel-zh.tex` (XeLaTeX). Build and editing conventions are in [Paper](Paper/README.md).
