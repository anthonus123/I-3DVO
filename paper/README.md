# Multi-intruder extension: paper and its measurements

`multi_intruder.pdf` (8 pp) is built from `multi_intruder.tex` and the figures in
`figures/`. Every number in it is produced by `multi/experiments.py` and written
to `results/multi/experiments.json`; nothing is typed into the text by hand.

Rebuild end to end:

    python3 -m multi.experiments --out results/multi     # ~12 min
    python3 -m multi.figures --out paper/figures
    cd paper && pdflatex multi_intruder && pdflatex multi_intruder

`pdflatex` here is TinyTeX, installed to `~/.TinyTeX` without root
(`~/.TinyTeX/bin/x86_64-linux` on PATH); the box has no system TeX.

## What the paper claims, and on what evidence

| claim | evidence |
|---|---|
| The extension is correct for `N = 1` | 1636 engaged encounters; both it and `i3dvo` leave the collision cone in every one |
| It is less aggressive than the thesis law | median turn 15.3 deg against 53.2 deg, and never larger, at zero margin |
| Continuous re-planning is required | commit-once: 0/400 collisions at `N = 1`, 317/400 at `N = 2`, 400/400 at `N = 6` |
| The limit is geometric, not algorithmic | feasible fraction of the speed sphere 79% at `N = 1` down to 1% at `N = 32` |

**Simulation only.** Nothing here has been flown. The `N = 1` agreement is against
`i3dvo`, which reproduces 47 recorded 2021 runs bit-exactly, and that is the
strongest available claim short of new flights. Section 6 of the paper lists the
rest of the limits: no speed increase, perfect state information, non-reactive
intruders, and short sensing distances excluded by design.
