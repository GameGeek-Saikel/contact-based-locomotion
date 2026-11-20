# Status matrix

This is the single status matrix for the architecture. Other documents link here instead of maintaining their own status tables. "Implemented" means code/tests exist; "Specified" means the target design is accepted but not measured; "Reference" is a borrowed comparison backend.

| Area | Status | Source |
|---|---|---|
| Kernel fixed tick/state/quantization | Implemented | [Kernel](Kernel.md), [Numeric model](../Reference/NumericModel.md) |
| Kernel contact budget/impulse/energy | Implemented | [Kernel](Kernel.md) |
| Horizontal/contact physical channel | Implemented for the kernel core; target contract v2 | [Claim boundary](ClaimBoundary.md) |
| Vertical height accounted channel | Specified; reference path provides accounting | [Claim boundary](ClaimBoundary.md) |
| Facing/yaw accounted channel | Specified; reference path provides accounting | [Claim boundary](ClaimBoundary.md) |
| Collision accounted channel | Implemented kernel slide; accounting specified | [Claim boundary](ClaimBoundary.md) |
| Phase model | Specified | [Phase model](PhaseModel.md) |
| Contact plan | Specified | [Contact plan](ContactPlan.md) |
| Contract v2 | Specified; V1 implemented | [Contract v2](ContractV2.md) |
| Determinism scope | Kernel fixed-point implemented; full-loop decision replay specified | [Contract v2](ContractV2.md) |
| PCMF field asset | Specified | [Field asset](FieldAsset.md) |
| PCMF pose/solve | Specified | [Motion adaptation](MotionAdaptation.md) |
| Force feedback | Specified; contract channel target | [Motion adaptation](MotionAdaptation.md) |
| Predictor-corrector | Specified; reference latch is fallback | [Latency](Latency.md) |
| 100-character animation budget | Design gate, not measured | [Performance budget](../Reference/PerformanceBudget.md) |
| End-to-end crowd budget | Design gate; kernel LOD/partition required | [Performance budget](../Reference/PerformanceBudget.md) |
| Terrain matrix | Specified, not measured | [Motion adaptation](MotionAdaptation.md) |
| Morphology contract | Kernel boundary implemented; PCMF field/retarget specified | [Contract v2](ContractV2.md) |
| Authoring/LDF/field format | Specified | [Field asset](FieldAsset.md), [LDF schema](../Reference/LdfSchema.md) |
| Modes/external/network | Specified boundary; network model not implemented | [Coupling](Coupling.md) |
| Motion Matching/foot-lock backend | Reference/comparison | [Animation runtime](../Implementation/AnimationRuntime.md) |

## Status rules

- A component is "Implemented" only with code/tests; a design is not a result.
- A target gate is not "passed" until the acceptance evidence exists.
- A reference backend is never evidence for the target architecture.
- The paper and README use this matrix's wording; they do not maintain parallel status tables.
