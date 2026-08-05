# The preprint

`preprint.pdf` (13 pp) is built from `preprint.tex`, the figures in `figures/`
and `references.bib`. It covers the velocity obstacle and
I-3DVO's three contributions, the definition and measurement of the closed-loop
settling time, the forward-projection replacement for the Eq (2.32) overturn
heuristic derived as a fixed point and carried through a worked example, the
simulation results, and the method's limitations and future work.

The worked example of Section 5.4, including its table of iterates, is printed
by `python3 -m paper.figure_data --worked`; its numbers come from the same `sim/`
calls the Monte Carlo uses.

**Every number in it is produced by a committed runner**; nothing is typed into
the text by hand. Rebuild end to end:

    python3 -m paper.figure_data --runs 200     # ~5 min, writes figures/run_data.json
    python3 -m paper.make_figures               # seconds, writes figures/proj_*.pdf
    cd paper && latexmk -pdf preprint.tex

`figure_data.py` is a data dump, not a new experiment: it drives
`sim/experiment_projected.py`'s own worker functions on the same seeds and keeps
per-run detail that the summary JSON discards. Its cell summaries must match
`results/chapter2/projected_n200.json` — verified 2026-08-05, cell for cell
(Eq (2.32) 0/0/1/27; saturated fractions 0.000 / 0.025 / 0.595 / 0.915).

The figures' three-colour categorical palette is an Okabe-Ito subset, validated
against the figure surface for colour-vision separation (worst adjacent pair
ΔE 11.0 deutan, 25.8 normal) rather than chosen by eye. Keep the assignment
fixed: Eq (2.32) vermillion, projection blue, `always90` green.

## Status of the claim

**Measured, not scored.** No acceptance criterion preceded the harness and the
rule's form was corrected twice against the population it was measured on. The
preprint says so in its abstract and in Section 6, and `SPIKE_LOG.md` item
**0---** holds the pre-registration that would fix it: tune on seed 20260805,
score on 20260727, `n = 500`, `always90` the mandatory control, primary cells
10 m and 6 m.

## Other files here

- `DIRECTIONS_II.md` — the five candidate research directions against the
  current velocity-obstacle literature, each with the test that would kill it,
  written before any of them was run.
- `references.bib` — the thesis's own bibliography plus the entries added for
  this work. Verified venues, not guessed: the minimum-time-horizon paper has an
  archival version (Shiller, Gal & Rimon, ROMANSY 18, 2010), and both Stern &
  Shiller acceleration-obstacle papers are arXiv preprints with no journal
  version as of August 2026.

The multi-intruder paper that used to live here (`multi_intruder.pdf`, 24 pp)
was removed with the `multi/` package on 2026-08-05; recover it with
`git checkout pre-cleanup-2026-08-05 -- paper/multi_intruder.tex multi results/multi`.
