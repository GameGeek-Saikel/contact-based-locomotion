# Architecture

Architecture documents describe how CBL separates displacement, pose, and the contract between them.

| Document | Content |
|---|---|
| [Overview](Overview.md) | Layer responsibilities, ownership, tick data flow |
| [Kernel](Kernel.md) | Displacement authority, stride constraints, contact model, guarantees |
| [Animation](Animation.md) | Motion Matching, transitions, foot lock, ground adaptation |
| [Coupling](Coupling.md) | Contracts, scheduler, authority modes, residual ledger |
| [Frame pipeline](FramePipeline.md) | Stage order, frequencies, one-tick semantics, replay |

For module layout, numeric conventions, and terminology, see [Kernel architecture](../Reference/KernelArchitecture.md), [Numeric model](../Reference/NumericModel.md), and [Glossary](../Reference/Glossary.md).
