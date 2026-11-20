# Architecture

Architecture documents describe how CBL separates displacement, pose, and the contract between them. They also separate what is implemented from what is a target design; see [Positioning](Positioning.md).

| Document | Content |
|---|---|
| [Positioning](Positioning.md) | Target architecture, claim boundary, contact programs, morphology, PCMF |
| [Overview](Overview.md) | Layer responsibilities, ownership, tick data flow |
| [Kernel](Kernel.md) | Displacement authority, stride constraints, contact model, guarantees |
| [Animation](Animation.md) | PCMF animation layer: inputs, field/solve, force feedback, report |
| [Coupling](Coupling.md) | Contracts, scheduler, authority modes, residual ledger |
| [Frame pipeline](FramePipeline.md) | Stage order, frequencies, one-tick semantics, replay |
| [Latency](Latency.md) | One-tick report staleness, prediction and correction design, acceptance plan |
| [Motion adaptation](MotionAdaptation.md) | Full PCMF specification: representation, equations, data, performance, validation |
| [Animation system review](AnimationSystemReview.md) | PCMF design review, approval conditions, risks, and acceptance gates |
| [Architecture review](ArchitectureReview.md) | Document-only review: physical claim boundary, predicted contact, phase plan, contract, determinism |
| [Foot slip metric](SlipMetric.md) | Absolute anchor slip: definition, lifecycle, gate, acceptance |

For module layout, numeric conventions, and terminology, see [Kernel architecture](../Reference/KernelArchitecture.md), [Numeric model](../Reference/NumericModel.md), and [Glossary](../Reference/Glossary.md). For borrowed components and credits, see [Borrowed components](../Reference/BorrowedComponents.md).
