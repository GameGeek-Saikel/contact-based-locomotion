# Architecture

Architecture documents describe how CBL separates displacement, pose, and the contract between them. The kernel is the
only body writer; the animation is the only pose writer; the coupling owns the directive slot and the contract. One data
model describes the drive: per-animation contact rows.

| Document | Content |
|---|---|
| [Positioning](Positioning.md) | The claim and what it is not |
| [Overview](Overview.md) | Three layers, one data model, the tick, and the design rules |
| [Drive model](DriveModel.md) | The row, the directive, the resolved row, the plant, the signed curve, the transition brake, the cone, and the energy ledger |
| [Drive numbers](DriveNumbers.md) | Derivations, worked tables, and conformance gates |
| [Kernel](Kernel.md) | Authority, contact budget and load, the cone, collision, accounted height and facing |
| [Frame pipeline](FramePipeline.md) | The normative tick, frequencies, latency, replay, degradation |
| [Claim boundary](ClaimBoundary.md) | Physical versus accounted channels, the ledgers, determinism, host trust |
| [Coupling](Coupling.md) | Contract ownership, authority modes, the directive slot, prediction, correction |
| [Motion contract](Contract.md) | Directive, resolved row, plant, query, report, capacities, validation |
| [Latency](Latency.md) | Predictor and corrector, contact states, debt, holes |
| [Phase model](PhaseModel.md) | Phase domain, patterns, rate, cadence clamp |
| [Contact plan](ContactPlan.md) | Footholds, support schedule, draft, commit, lease, release ticks |
| [Slip metric](SlipMetric.md) | Anchor slip: definition, lifecycle, threshold, gate |
| [Animation](Animation.md) | The PCMF layer: inputs, field and solve, force feedback, report, proposed directive |
| [Motion adaptation](MotionAdaptation.md) | The full PCMF specification: representation, equations, data, validation |
| [PCMF acceptance gates](AnimationSystemReview.md) | Data, performance, authority, force, terrain, determinism gates |
| [Field asset](FieldAsset.md) | Field binary format, patterns, coverage, hot reload |
| [Conformance status](Status.md) | The implementation dashboard; not normative |

The module layout, the numeric conventions, and the terminology are in
[Kernel architecture](../Reference/KernelArchitecture.md), [Numeric model](../Reference/NumericModel.md), and
[Glossary](../Reference/Glossary.md). The authoring sources are
[Locomotion profile](../Reference/LocomotionProfile.md) for the designer and [Project config](../Reference/ProjectConfig.md) for
the technical artist.
