# Architecture

Architecture documents describe how CBL separates displacement, pose, and the contract between them. They also separate what is implemented from what is a target design; see [Positioning](Positioning.md).

| Document | Content |
|---|---|
| [Positioning](Positioning.md) | Claim boundary, fully physical definition, contact programs, morphology, borrowed stack, performance position |
| [Overview](Overview.md) | Layer responsibilities, ownership, tick data flow |
| [Kernel](Kernel.md) | Displacement authority, stride constraints, contact model, guarantees |
| [Animation](Animation.md) | Borrowed Motion Matching baseline, transitions, foot lock, ground adaptation |
| [Coupling](Coupling.md) | Contracts, scheduler, authority modes, residual ledger |
| [Frame pipeline](FramePipeline.md) | Stage order, frequencies, one-tick semantics, replay |
| [Latency](Latency.md) | One-tick report staleness, prediction and correction design, acceptance plan |
| [Motion adaptation](MotionAdaptation.md) | Target contact-constrained animation adaptation layer (PCMF) |
| [Animation system review](AnimationSystemReview.md) | Independent review against the five owner requirements, verdict, conditions, and validation matrix |
| [Foot slip metric](SlipMetric.md) | Absolute contact-to-anchor slip: review, implementation status, and remaining speed-based gates |

For module layout, numeric conventions, and terminology, see [Kernel architecture](../Reference/KernelArchitecture.md), [Numeric model](../Reference/NumericModel.md), and [Glossary](../Reference/Glossary.md). For borrowed components and credits, see [Borrowed components](../Reference/BorrowedComponents.md).
