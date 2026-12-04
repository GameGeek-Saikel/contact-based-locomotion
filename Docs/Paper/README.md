# CBL architecture paper

The architecture and kernel model as a LaTeX paper in two languages.

| File | Language | Engine |
|---|---|---|
| `cbl-kernel-en.tex` | English | pdfLaTeX or LuaLaTeX |
| `cbl-kernel-zh.tex` | Chinese | XeLaTeX (ctex) |

The sources share one section order, one equation set, one table set, and one bibliography. Figures resolve from
`../Assets/`. The source files are the deliverable; build products are local.

## Build

From this directory:

```bash
latexmk -pdf cbl-kernel-en.tex       # English
latexmk -xelatex cbl-kernel-zh.tex   # Chinese
```

Do not pass `-pdf` for the Chinese source: `ctexart` requires XeLaTeX, and pdfLaTeX stops with
`XeTeX is required to compile this document`. The source also carries `% !TEX program = xelatex` for editors.
In VS Code, set the LaTeX Workshop recipe for the Chinese root file to use `-xelatex`; the default `-pdf` recipe
cannot compile `ctexart`.

Both sources use `article` or `ctexart` with `amsmath`, `booktabs`, `graphicx`, `hyperref`, `listings`, `caption`,
`float`, and `microtype`. A full TeX Live installation provides every package; a minimal one needs those plus
`ctex` for the Chinese source. A clean build has no undefined reference, missing citation, or error.

## Content

The paper specifies the architecture around one designer contract:

- A movement designer authors, per animation, per contact part, and per contact segment, a minimum static friction
  coefficient, an onset that delays the drive after landing, the forward lobe of a signed whole-body contact impulse
  in newton-seconds, and a sampled signed shape over the delivery window. The shape is a short cumulative curve: its
  positive increments sum to one, its last sample is the net share, and the curve may rise above that sample and fall
  back, so a row can take impulse back before or after it pushes; its net contact impulse is `G(1) * impulse`. The row is
  calibrated on flat ground at its `friction`, with no resistance and a 2% cone margin. The animation
  ID is the key; the designer file is normative and holds no speed, no bone name, and no absorption key.
- A drive model turns each contact into a plant with one clock and a signed delivery counter. The per-tick share is
  the increment of the signed curve, and the plant delivers the row's net impulse. Body speed is the integral of the
  net contact impulse, not a fixed point; a steady loop is a row set whose signed lobes cancel over the cycle, and
  the studio fits the rows to one animation's continuous motion and balances a loop's net. The kernel adds a
  transition brake the profile does not author: one g of the medium on no movement input with a loaded contact and on
  a movement state change, served before the drive, booked to `ContactWork`, and never reversing the body. It is a contract target for the kernel, not a tree fact, and the studio
  preview does not replay it.
- The kernel owns horizontal displacement under authority, load, friction, and collision, and keeps height,
  facing, collision, and display as accounted channels with explicit writers and budgets.
- The PCMF owns pose, the phase proposal, the contact plan, and anchors, and its matrix supplies the blend weights
  over active animations. Its phase rate is the achieved speed over the binding's stride, clamped at the maximum
  cadence, and its contact plan supplies the drive window.
- A predictor--corrector removes the one-tick report staleness while the kernel stays the only body writer.

The paper states what it does not establish: the body is upright, yaw-only, and quasi-static; flight, jump, falling,
landing impulse, and contact torque are out of scope; the signed drive model and the phase feedback are implemented
and unit-tested in the design-side solver, but the kernel transition brake is a contract target and the drive
conformance gates have no measured result; and the PCMF is a bounded prototype with no quality or performance claim. The studio preview is a
debug replay of one animation's continuous motion: it has no stop, no reverse, and no transition brake, and it is not
a calibrated physics acceptance. Motion Matching, inertialization, foot IK and lock, ground rebase, capsule movement,
and the assets are borrowed reference components.

- [Drive model](../Architecture/DriveModel.md) and [Drive numbers](../Architecture/DriveNumbers.md)
- [Locomotion profile](../Reference/LocomotionProfile.md), the authoring surface
- [Positioning](../Architecture/Positioning.md) and [Claim boundary](../Architecture/ClaimBoundary.md)
- [Phase model](../Architecture/PhaseModel.md), [Contact plan](../Architecture/ContactPlan.md),
  [Motion contract](../Architecture/Contract.md)
- [Status](../Architecture/Status.md), the canonical matrix for what runs in the tree, what is not in it, and what is borrowed

## Editing conventions

- Keep the two sources in sync: section order, claims, equations, table structure and numbering, and references
  must match. Translate prose; never translate a label, a citation key, a unit, or a field name.
- Keep one paragraph per source line. Do not hard-wrap prose.
- Use `\cite` for every external claim and every web resource, and keep bibliography entries complete.
- Label each status statement as runs in the tree (with its test), not in the tree, or borrowed.
  [Status](../Architecture/Status.md) is the only matrix; the paper does not keep a parallel one.
- Use the terms of the architecture documents: plant, enable switch, signed shape, net share, transition brake,
  delivery counter, transmission, PCMF matrix, release rule, contact plan, plan draft, committed plan, contact hole,
  prediction debt, visible root. Do not reintroduce an absorption key, an absorption rate, or a fixed-point speed
  claim.
- Do not introduce a target speed, a servo, or a prescribed-velocity stance. A sentence that needs one is
  describing a design this paper does not specify.
