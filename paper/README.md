# Paper: Real-Time Systems special issue submission

Target: Springer *Real-Time Systems*, special issue "African Perspectives on Real-Time and Cyber-Physical
Systems", deadline 2026-12-31. Double-anonymous review.

- `main.tex`: anonymized manuscript (Springer Nature `sn-jnl` class, author-year references via `sn-mathphys-ay`).
- `title_page.tex`: separate, NON-anonymous title page (authors, affiliations, declarations). Upload separately.
- `references.bib`: bibliography. DOIs still to add.
- `figures/`: PDF figures.
- `sn-jnl.cls`, `sn-mathphys-ay.bst`: Springer Nature template files (copy distributed with rstudio/rticles).
  If the journal asks for the newest template, replace these two files with those from Springer's current
  LaTeX template zip; the source should not need changes.

Red `[PENDING: ...]` markers are placeholders for experiments H and T and for the timing literature. Fill them
only with numbers and verdicts recorded in `phase2_multisensor/DECISIONS.md`.

The Gazebo range-artifact side finding from `docs/report/report.tex` is left out: it is outside the research question.

Overleaf: New Project > Upload Project > `paper_overleaf.zip` (built from this folder). Set the main document to
`main.tex`. Compiler: pdfLaTeX.

Build locally: `pdflatex main && bibtex main && pdflatex main && pdflatex main`.
