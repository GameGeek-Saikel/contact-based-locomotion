# CBL architecture paper

This directory contains the CBL architecture and kernel model as a LaTeX paper in two languages:

| File | Language | Engine |
|---|---|---|
| `cbl-kernel-en.tex` | English | pdfLaTeX or LuaLaTeX |
| `cbl-kernel-zh.tex` | Chinese | XeLaTeX (ctex) |

The sources are self-contained and share the same section order, equations, tables, and references. Figures resolve from `../Assets/`. No compiled PDF is committed: generated PDFs, auxiliary files, and logs are ignored, and the source files are the deliverable.

## Build

From this directory:

```bash
latexmk -pdf cbl-kernel-en.tex       # English
latexmk -xelatex cbl-kernel-zh.tex   # Chinese
```

Both sources use `article`/`ctexart`, `amsmath`, `booktabs`, `graphicx`, `hyperref`, `listings`, `caption`, and `float`. A full TeX Live installation provides every package; a minimal installation needs those packages plus `ctex` for the Chinese source. A clean build has no undefined references, missing citations, or overfull boxes; an underfull line in a narrow table cell is acceptable.

## Content

The paper specifies the CBL architecture: the physical kernel, the physics-coupled motion field (PCMF), the coupling contract, the latency predictor-corrector, and the validation plan. It states the claim boundary explicitly:

- The kernel is implemented and verified for horizontal/contact state; vertical height, facing, and collision are accounted kinematic channels, not contact impulses.
- The PCMF is the specified target animation architecture: compact field, discrete contact patterns, contact plan, one contact solve, and force feedback.
- Phase, contact-pattern, contact-plan, field-asset, motion-contract, determinism, and validation models are specified; the borrowed Motion Matching backend is not the target. Performance and scaling are future work.
- The predictor-corrector validates plan, phase, anchor, and confidence; caps impulse; books prediction debt; and measures unpredicted contact transitions by hole rate, impulse, and duration. It does not claim an absolute no-hole path.
- Motion Matching, inertialization, foot IK, foot lock, ground rebase, capsule movement, and the animation assets are borrowed reference components, not the target architecture.

The paper is not a claim that the borrowed demo stack is CBL's contribution. See [Borrowed components](../Reference/BorrowedComponents.md), [Positioning](../Architecture/Positioning.md), [Claim boundary](../Architecture/ClaimBoundary.md), [Phase model](../Architecture/PhaseModel.md), [Contact plan](../Architecture/ContactPlan.md), [Motion contract](../Architecture/Contract.md), [Field asset](../Architecture/FieldAsset.md), [Motion adaptation](../Architecture/MotionAdaptation.md), and [Status](../Architecture/Status.md). Architecture and implementation details that change with the code remain in [`../Architecture/`](../Architecture/README.md) and [`../Implementation/`](../Implementation/README.md).

## Editing conventions

- Keep the English and Chinese sources in sync: section order, claims, equations, table structure and numbering, and references must match.
- Use one paragraph per source line. Do not hard-wrap prose.
- Use `\cite` for every external claim and every web resource. Keep the bibliography entries complete: authors, title, venue, year, and DOI or URL with an access date.
- Label every status statement as implemented, specified, or borrowed. The canonical status matrix is [Status](../Architecture/Status.md).
- Use the same terms as the architecture documents: canonical state, accounted kinematic channel, contact plan, plan draft, committed plan, contact hole, prediction debt, and visible root.
- Do not add a PDF, log, or auxiliary file to the repository. The build outputs are local artifacts.
