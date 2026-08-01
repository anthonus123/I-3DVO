# Multi-intruder extension: paper and its measurements

`multi_intruder.pdf` (12 pp) is built from `multi_intruder.tex` and the figures in
`figures/`. Every number in it is produced by `multi/experiments.py` and written
to `results/multi/experiments.json`; nothing is typed into the text by hand.

Rebuild end to end:

    python3 -m multi.experiments --out results/multi     # ~13 min, all six experiments
                                                        # (the four sweeps dominate; the two
                                                        #  exemplar experiments are ~20 s)
    python3 -m multi.figures --out paper/figures
    cd paper && pdflatex multi_intruder && pdflatex multi_intruder

To re-measure one experiment without paying for the sweeps, `--only` merges into
the existing JSON and leaves the rest untouched:

    python3 -m multi.experiments --only walkthrough exemplar_search

`pdflatex` here is TinyTeX, installed to `~/.TinyTeX` without root
(`~/.TinyTeX/bin/x86_64-linux` on PATH); the box has no system TeX.

## The figures

No figure re-implements the simulation. The three exemplar figures are drawn
from a `simulate.Trace` recorded by the same `run_stream` loop that produces the
tables, so a figure cannot drift from the measurement it illustrates. (An
earlier version re-flew the encounter by hand inside `figures.py`; that is what
`test_recording_a_trace_does_not_change_the_run` now guards against.)

| figure | what it is for |
|---|---|
| `encounter.pdf` | the walkthrough encounter in plan and elevation, flown both ways, one shared frame |
| `timeline.pdf` | the same encounter against time: separations, commands, and the trigger |
| `sphere.pdf` | the set the policy actually searches, at both decisions — equal-area, centred on the current heading |
| `scenario.pdf` | the fixed-collision-point construction against the stream one, both flown |
| `replanning.pdf`, `feasible_fraction.pdf`, `turn_comparison.pdf` | the aggregate results |

The exemplar encounter is **not** chosen by eye. `experiment_exemplar_search`
scans 400 seeds against four criteria fixed in advance and breaks the tie on the
shortest spawn window; it selects seed 331, which is what the figures draw.

## What the paper claims, and on what evidence

| claim | evidence |
|---|---|
| The extension is correct for `N = 1` | 1636 engaged encounters; both it and `i3dvo` leave the collision cone in every one |
| It is less aggressive than the thesis law | median turn 15.3 deg against 53.2 deg, and never larger, at zero margin |
| Continuous re-planning is required | commit-once: 0/400 collisions at `N = 1`, 317/400 at `N = 2`, 400/400 at `N = 6` |
| The limit is geometric, not algorithmic | feasible fraction of the speed sphere 79% at `N = 1` down to 1% at `N = 32` |
| The obvious benchmark is not a multi-intruder one | fixed collision point, 200 runs per point: median turn 19.5 deg at `N = 1`, 21.0 deg at `N = 24`, no collisions at any `N` |

**Simulation only.** Nothing here has been flown. The `N = 1` agreement is against
`i3dvo`, which reproduces 47 recorded 2021 runs bit-exactly, and that is the
strongest available claim short of new flights. Section 7 of the paper lists the
rest of the limits: no speed increase, perfect state information, non-reactive
intruders, and short sensing distances excluded by design.
