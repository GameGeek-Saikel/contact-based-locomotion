# Paper

The architecture paper in English and Chinese. Both sources share one section order, one
equation set, and one bibliography.

| Source | PDF | Language | Engine |
|---|---|---|---|
| `cbl-pure-physics-en.tex` | [cbl-pure-physics-en.pdf](cbl-pure-physics-en.pdf) | English | pdfLaTeX |
| `cbl-pure-physics-zh.tex` | [cbl-pure-physics-zh.pdf](cbl-pure-physics-zh.pdf) | Chinese | XeLaTeX (ctex) |

## Build

```bash
cd Docs/Paper
latexmk -pdf cbl-pure-physics-en.tex
latexmk -xelatex cbl-pure-physics-zh.tex
```

The PDFs are tracked so the repository has a read-ready copy. The `.tex` sources remain the
source of truth: rebuild both PDFs after editing either source, and commit the source and PDF
together. Auxiliary files are not committed. A clean build has no undefined reference, missing
citation, or error.

## Scope

The paper describes the current tree: the signed contact-row contract, the fixed-point kernel,
the pure-physics host, the studio, and the measured results. The fused and animation layers
are stated as experimental and are not used as evidence.