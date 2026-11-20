# Architecture

Architecture documents describe how CBL separates displacement, pose, and the contract between them. They also separate what is implemented from what is a target design. The canonical status matrix is [Status](Status.md); open work is tracked in [Improvement backlog](ImprovementBacklog.md).

| Document | Content |
|---|---|
| [Positioning](Positioning.md) | Target architecture, claim boundary, contact programs, morphology, PCMF |
| [Overview](Overview.md) | Layer responsibilities, ownership, tick data flow |
| [Kernel](Kernel.md) | Displacement authority, prescribed-velocity support boundary, contact model, guarantees |
| [Animation](Animation.md) | PCMF animation layer: inputs, field/solve, force feedback, report |
| [Coupling](Coupling.md) | Contracts, scheduler, authority modes, residual ledger |
| [Frame pipeline](FramePipeline.md) | Stage order, frequencies, one-tick semantics, replay |
| [Latency](Latency.md) | Predictor-corrector with plan/phase validity, impulse cap/debt, transitions |
| [Claim boundary](ClaimBoundary.md) | Physical horizontal/contact vs accounted height/facing/collision |
| [Phase model](PhaseModel.md) | Phase domain, patterns, windows, events/conflicts |
| [Contact plan](ContactPlan.md) | Footholds, support schedule, failure/fallback |
| [Contract v2](ContractV2.md) | Fields, units, capacities, validation, pose transport, determinism, modes/network |
| [Field asset](FieldAsset.md) | Field binary format, contact patterns, coverage, hot reload |
| [Status matrix](Status.md) | Canonical status matrix for the architecture |
| [Improvement backlog](ImprovementBacklog.md) | Open architecture issues with owners, closure conditions, and evidence links |
| [Motion adaptation](MotionAdaptation.md) | Full PCMF specification: representation, equations, data, performance, validation |
| [PCMF acceptance gates](AnimationSystemReview.md) | Data, performance, authority, force, terrain, and determinism gates |
| [Foot slip metric](SlipMetric.md) | Absolute anchor slip: definition, lifecycle, gate, acceptance |

For module layout, numeric conventions, and terminology, see [Kernel architecture](../Reference/KernelArchitecture.md), [Numeric model](../Reference/NumericModel.md), and [Glossary](../Reference/Glossary.md). For borrowed components and credits, see [Borrowed components](../Reference/BorrowedComponents.md).
