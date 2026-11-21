# Status matrix

This is the canonical status matrix for the architecture. Other documents may restate
the local status of a component; if a summary conflicts with this page, this page wins.
"Implemented" means code/tests exist; "Prototype" means a bounded implementation exists
but the target gates are not met; "Specified" means the target design is accepted but
not measured; "Reference" is a borrowed comparison backend.

| Area | Status | Source |
|---|---|---|
| Kernel fixed tick/state/quantization | Implemented | [Kernel](Kernel.md), [Numeric model](../Reference/NumericModel.md) |
| Kernel contact budget/impulse | Implemented; per-loaded-limb CoP QP, single-support feasibility, safe infeasibility specified | [Kernel](Kernel.md), [Numeric model](../Reference/NumericModel.md) |
| Kernel energy/braking ledger | Implemented active budget; brake/friction/impact/regen split and impulse debt specified | [Numeric model](../Reference/NumericModel.md) |
| Angular momentum and lift actuator ledger | Specified; yaw accounted, contact torque zero | [Numeric model](../Reference/NumericModel.md), [Claim boundary](ClaimBoundary.md) |
| Body model | Upright, yaw-only, quasi-static load; no CoM/inertia/pitch/roll/falling/contact torque | [Claim boundary](ClaimBoundary.md) |
| Horizontal/contact physical channel | Implemented for the kernel core; motion contract fields installed | [Claim boundary](ClaimBoundary.md) |
| Vertical height accounted channel | Specified support-height plan; ballistic flight/jump/fall/landing out of scope | [Claim boundary](ClaimBoundary.md) |
| Facing/yaw accounted channel | Specified; reference path provides accounting | [Claim boundary](ClaimBoundary.md) |
| Collision accounted channel | Implemented kernel slide; accounting specified | [Claim boundary](ClaimBoundary.md) |
| Phase model | Prototype implemented in PCMF; calibration and full conflict matrix specified | [Phase model](PhaseModel.md) |
| Contact plan | Prototype plan draft/validate/commit in PCMF + coupling; full planner cadence/terrain gates specified | [Contact plan](ContactPlan.md) |
| Plan lifecycle and lease | Implemented in the motion scheduler; refresh versus change tested | [Contact plan](ContactPlan.md) |
| Predicted contact report | Prototype predictor/corrector implemented in the motion scheduler | [Latency](Latency.md), [Contract](Contract.md) |
| Visible-root composition | Preview composes PoseRootOffset + DisplayRootResidual + bounded coupling correction into the visible pose; full caps/ledger specified | [Motion adaptation](MotionAdaptation.md), [Contract](Contract.md) |
| Motion contract | Fixed-capacity blocks implemented; binary field asset and full validation matrix specified | [Contract](Contract.md) |
| Determinism scope | Kernel fixed-point implemented; PCMF prototype deterministic for the same input sequence; full decision-record replay specified | [Contract](Contract.md) |
| PCMF field asset | Specified; the prototype builds a procedural humanoid field | [Field asset](FieldAsset.md) |
| PCMF pose/solve | Prototype implemented for a humanoid, two-limb contact solve | [Motion adaptation](MotionAdaptation.md) |
| Force feedback | Prototype per-limb pose/phase response; full force gate and stability campaign specified | [Motion adaptation](MotionAdaptation.md) |
| Predictor-corrector | Prototype implemented; full latency/phase/terrain matrix specified | [Latency](Latency.md) |
| 100-character performance | Future planning reference, not a gate or measurement | [Performance budget](../Reference/PerformanceBudget.md) |
| End-to-end crowd budget | Future planning reference; kernel LOD/partition is a planning assumption | [Performance budget](../Reference/PerformanceBudget.md) |
| Terrain matrix | Flat/slope/step prototype tests; full specified matrix not measured | [Motion adaptation](MotionAdaptation.md) |
| Morphology/authoring schemas | `MorphologyProfile`, compatibility, retarget, style, coverage, LDF arrays specified | [Contract](Contract.md), [Field asset](FieldAsset.md) |
| Authoring/LDF/field format | Implemented LDF path; binary PCMF field format specified | [Field asset](FieldAsset.md), [LDF schema](../Reference/LdfSchema.md) |
| Modes/external authority | Specified; authority token and freeze/resume | [Coupling](Coupling.md) |
| Network reconciliation | Out of scope; no wire/rollback claim | [Coupling](Coupling.md) |
| Motion Matching/foot-lock backend | Reference/comparison | [Animation runtime](../Implementation/AnimationRuntime.md) |
| PCMF preview layers | Implemented `--mode fused`, `physics`, and `animation` (`pcmf` alias) through the PCML loop; kernel-owned layers tested | [PCMF preview](../Implementation/PcmfPreview.md) |
| Demo showcase layers | Implemented fused Demo body, real-UAL clip physics showcase, and PCMF-only animation showcase; borrowed reference modes retained | [Demo](../Implementation/Demo.md) |
| Kernel generic boundary | Reference biped field/skeleton and demo host adapters live under `Demo/Reference/`; `Cbl/Animation/Pcmf` accepts a caller-built field | [Demo](../Implementation/Demo.md), [Kernel architecture](../Reference/KernelArchitecture.md) |

## Status rules

- A component is "Implemented" only with code/tests; a design is not a result.
- A target gate is not "passed" until the acceptance evidence exists.
- A reference backend is never evidence for the target architecture.
- The paper uses this matrix's implemented/specified distinction; it does not reproduce
  project budgets, performance targets, or acceptance gates. The README links here
  instead of maintaining a parallel status table.
