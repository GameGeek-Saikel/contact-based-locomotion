# CBL architecture paper

This directory contains the CBL architecture and kernel model as a LaTeX paper in two languages:

| File | Language | Engine |
|---|---|---|
| `cbl-kernel-en.tex` | English | pdfLaTeX or LuaLaTeX |
| `cbl-kernel-zh.tex` | Chinese | XeLaTeX (ctex) |

The sources are self-contained. Figures resolve from `../Assets/`. No compiled PDF is committed because the repository does not require a TeX installation. Generated PDFs and LaTeX auxiliary files are ignored by `.gitignore`; the source files are the deliverable.

## Build

English:

```bash
cd Docs/Paper
latexmk -pdf cbl-kernel-en.tex
```

Chinese:

```bash
cd Docs/Paper
latexmk -xelatex cbl-kernel-zh.tex
```

Both documents use `article`/`ctexart`, `amsmath`, `booktabs`, `graphicx`, `hyperref`, and `listings`. A full TeX Live installation provides every package; a minimal installation needs those packages plus `ctex` for the Chinese source.

## Scope

The paper describes the CBL architecture: the physical kernel, the physics-coupled motion field (PCMF), the coupling contract, the latency predictor-corrector, and the validation plan. It states the claim boundary explicitly:

- The kernel is implemented/verified for horizontal/contact; vertical height, facing, and collision are accounted kinematic channels, not contact impulses.
- The PCMF is the specified target animation architecture: compact field + discrete contact patterns + contact plan + one contact solve + force feedback.
- Phase/contact-pattern, contact-plan, field-asset, contract-v2, determinism, and validation models are specified; the borrowed Motion Matching backend is not the target. Performance and scaling are future work.
- The predictor-corrector validates plan/phase/anchor/confidence, caps impulse, books prediction debt, and measures unpredicted contact transitions by hole rate, impulse, and duration; it does not claim an absolute no-hole path.
- Motion Matching, inertialization, foot IK, foot lock, ground rebase, capsule movement, and the assets are borrowed reference components, not the target architecture.

The paper is not a claim that the borrowed demo stack is CBL's contribution. See [Borrowed components](../Reference/BorrowedComponents.md), [Positioning](../Architecture/Positioning.md), [Claim boundary](../Architecture/ClaimBoundary.md), [Phase model](../Architecture/PhaseModel.md), [Contact plan](../Architecture/ContactPlan.md), [Contract v2](../Architecture/ContractV2.md), [Field asset](../Architecture/FieldAsset.md), [Motion adaptation](../Architecture/MotionAdaptation.md), and [Status](../Architecture/Status.md). Architecture and implementation details that change with the code remain in [`../Architecture/`](../Architecture/README.md) and [`../Implementation/`](../Implementation/README.md).
