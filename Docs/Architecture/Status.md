# Status matrix

This is the canonical status matrix for the architecture. Other documents may restate the local status of a component; if a summary conflicts with this page, this page wins. "Implemented" means code/tests exist; "Specified" means the target design is accepted but not measured; "Reference" is a borrowed comparison backend.

| Area | Status | Source |
|---|---|---|
| Kernel fixed tick/state/quantization | Implemented | [Kernel](Kernel.md), [Numeric model](../Reference/NumericModel.md) |
| Kernel contact budget/impulse | Implemented; per-loaded-limb CoP QP, single-support feasibility, safe infeasibility specified | [Kernel](Kernel.md), [Numeric model](../Reference/NumericModel.md) |
| Kernel energy/braking ledger | Implemented active budget; brake/friction/impact/regen split and impulse debt specified | [Numeric model](../Reference/NumericModel.md) |
| Angular momentum and lift actuator ledger | Specified; yaw accounted, contact torque zero | [Numeric model](../Reference/NumericModel.md), [Claim boundary](ClaimBoundary.md) |
| Body model | Upright, yaw-only, quasi-static load; no CoM/inertia/pitch/roll/falling/contact torque | [Claim boundary](ClaimBoundary.md) |
| Horizontal/contact physical channel | Implemented for the kernel core; target contract v2 | [Claim boundary](ClaimBoundary.md) |
| Vertical height accounted channel | Specified support-height plan; ballistic flight/jump/fall/landing out of scope | [Claim boundary](ClaimBoundary.md) |
| Facing/yaw accounted channel | Specified; reference path provides accounting | [Claim boundary](ClaimBoundary.md) |
| Collision accounted channel | Implemented kernel slide; accounting specified | [Claim boundary](ClaimBoundary.md) |
| Phase model | Specified | [Phase model](PhaseModel.md) |
| Contact plan | Specified | [Contact plan](ContactPlan.md) |
| Plan lifecycle and lease | Specified | [Contact plan](ContactPlan.md) |
| Predicted contact report | Specified strict whitelist; `PreContactImpulse` request and expected normal impulse | [Latency](Latency.md), [Contract v2](ContractV2.md) |
| Visible-root composition | Specified: `PoseCorrection` + `DisplayRootResidual`; caps/ledger; reference grounding not target | [Motion adaptation](MotionAdaptation.md), [Contract v2](ContractV2.md) |
| Contract v2 | Specified; V1 implemented; v2 is C++-only with a stable C ABI subset | [Contract v2](ContractV2.md) |
| Determinism scope | Kernel fixed-point implemented; full-loop decision replay specified | [Contract v2](ContractV2.md) |
| PCMF field asset | Specified | [Field asset](FieldAsset.md) |
| PCMF pose/solve | Specified | [Motion adaptation](MotionAdaptation.md) |
| Force feedback | Specified; contract channel target | [Motion adaptation](MotionAdaptation.md) |
| Predictor-corrector | Specified; reference latch is fallback | [Latency](Latency.md) |
| 100-character performance | Future planning reference, not a gate or measurement | [Performance budget](../Reference/PerformanceBudget.md) |
| End-to-end crowd budget | Future planning reference; kernel LOD/partition is a planning assumption | [Performance budget](../Reference/PerformanceBudget.md) |
| Terrain matrix | Specified, not measured | [Motion adaptation](MotionAdaptation.md) |
| Morphology/authoring schemas | `MorphologyProfile`, compatibility, retarget, style, coverage, LDF arrays specified | [Contract v2](ContractV2.md), [Field asset](FieldAsset.md) |
| Authoring/LDF/field format | Specified | [Field asset](FieldAsset.md), [LDF schema](../Reference/LdfSchema.md) |
| Modes/external authority | Specified; authority token and freeze/resume | [Coupling](Coupling.md) |
| Network reconciliation | Out of scope; no wire/rollback claim | [Coupling](Coupling.md) |
| Motion Matching/foot-lock backend | Reference/comparison | [Animation runtime](../Implementation/AnimationRuntime.md) |

## Status rules

- A component is "Implemented" only with code/tests; a design is not a result.
- A target gate is not "passed" until the acceptance evidence exists.
- A reference backend is never evidence for the target architecture.
- The paper uses this matrix's implemented/specified distinction; it does not reproduce project budgets, performance targets, or acceptance gates. The README links here instead of maintaining a parallel status table.
