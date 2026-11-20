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

The paper describes the system architecture, the kernel contract, the contact and impulse model, the coupling interface, the implementation, and the verified properties. It also states the claim boundary:

- What is fully physical and what is animation-driven.
- Which animation, controller, IK, and grounding components are borrowed.
- Which parts are implemented and which are target designs (one-tick latency, motion adaptation).

The paper is not a claim that the borrowed demo stack is CBL's contribution. See [Borrowed components](../Reference/BorrowedComponents.md) and [Positioning](../Architecture/Positioning.md). Architecture and implementation details that change with the code remain in [`../Architecture/`](../Architecture/README.md) and [`../Implementation/`](../Implementation/README.md).
