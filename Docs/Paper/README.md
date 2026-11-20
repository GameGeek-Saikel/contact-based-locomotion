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

- The kernel is implemented and verified; the PCMF is the specified target animation architecture.
- The PCMF is a compact field of phase-parameterized primitives, evaluated by continuous weights and projected by one contact-constrained solve, with per-limb force feedback.
- The one-tick report staleness is removed by a predictor-corrector, not a permanent latch.
- Motion Matching, inertialization, foot IK, foot lock, ground rebase, capsule movement, and the assets are borrowed reference components, not the target architecture.

The paper is not a claim that the borrowed demo stack is CBL's contribution. See [Borrowed components](../Reference/BorrowedComponents.md), [Positioning](../Architecture/Positioning.md), [Motion adaptation](../Architecture/MotionAdaptation.md), and [Animation system review](../Architecture/AnimationSystemReview.md). Architecture and implementation details that change with the code remain in [`../Architecture/`](../Architecture/README.md) and [`../Implementation/`](../Implementation/README.md).
