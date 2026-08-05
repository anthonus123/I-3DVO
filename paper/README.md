# Multi-intruder extension: paper and its measurements

`multi_intruder.pdf` (24 pp) is built from `multi_intruder.tex`, the figures in
`figures/` and `references.bib`. Every number in it is produced by a committed
runner and written to JSON under `results/multi/`; nothing is typed into the
text by hand. That invariant has been broken once (an 18.9 degree figure quoted
from a single run), so it is re-checked after every editing session by matching
each numeral in the new prose against the JSON.

**Three runners, not one** — corrected 2026-08-04, when this file still said
every number came from `multi/experiments.py`. It does not, and had not since
2026-08-02: the complement result and the exactness ablation, which are now the
paper's spine, come from two standalone runners that `experiments.py` does not
dispatch. They were left standalone deliberately — merging them would re-stamp
the eleven byte-identical JSONs listed under the provenance caveat below — and
they carry their own pre-registered criterion documents. The invariant holds;
its description here did not.

| runner | writes | covers |
|---|---|---|
| `multi/experiments.py` (17 experiments) | `experiments.json` | everything in the results sections except the two below |
| `multi/experiment_margin_rate.py` | `margin_rate.json`, `margin_rate_sparse.json`, `margin_rate_ladder.json` | the margin/re-planning 2x2 (`results/multi/MARGIN_RATE.md`, `MARGIN_CRITERION.md`) |
| `multi/experiment_exact.py` | `exact.json` | the exact-in-azimuth ablation (`results/multi/EXACT.md`) |

Rebuild end to end:

    python3 -m multi.experiments --out results/multi     # ~45 min, all 17 experiments
    python3 -m multi.experiment_margin_rate                     # 912 s, the rate x arm grid
    python3 -m multi.experiment_margin_rate --sweep sparse-2x2  # 249 s, the 2x2
    python3 -m multi.experiment_margin_rate --sweep ladder      # 373 s, the ladder gap
    python3 -m multi.experiment_exact                           # the exactness ablation
    python3 -m multi.figures --out paper/figures
    python3 -m multi.figures3d --out paper/figures
    cd paper && pdflatex multi_intruder && bibtex multi_intruder \
        && pdflatex multi_intruder && pdflatex multi_intruder

(`--workers 4` on the sweeps; the times above are at that setting. Each
`--sweep` writes its own committed path by default.)

**The two `--sweep` modes were added 2026-08-04 and the files they now write
are byte-verified against what they replaced.** All sixteen cells — eight in
each — reproduce every field, so the numbers in the write-ups and in the claim
table below are unchanged; what they gained is a provenance header and a
command that regenerates them.

**Provenance caveat.** `--only` rewrites the `generated` stamp for the whole
file even when it merges a single experiment, so that date refers to the newest
part rather than to all of it. As committed, `missions`, `speed_ladder`,
`ladder_closed_loop` and `plane_family` are from 2026-08-01; `replanning`,
`single_intruder`, `density`, `feasible_fraction`, `walkthrough`, `fixed_point`
and `exemplar_search` are from 2026-07-31 and are byte-identical to their
original measurement.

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
| `walkthrough3d.pdf` | Figure 1: the Section 2 encounter flown both ways, in 3D (replaced a plan-and-elevation pair reported as unclear) |
| `mission3d.pdf` | **the headline picture**: one encounter in 3D, flown straight into neutral mission traffic and then under the law |
| `mission_separations.pdf` | the same encounter as distance against time, where "inside the protected zone" is a line on the page |
| `gallery3d.pdf` | all six scenario families at their lowest qualifying seed |

The three 3D figures are produced by `multi/figures3d.py` and obey the same rule:
every track is a recorded `simulate.Trace`, and every counterfactual comes from
`mission.unavoided_separations`, which is the scenario's own closed form.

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
| It clears neutral mission traffic | six families x 200 seeds: 0 collisions in 1200 encounters, largest turn anywhere 25.8 deg |
| ...but the re-planning claim is conditional on the traffic model | commit-once breaches 79% of converging `N = 2` encounters and 23.5% of neutral-mission ones |
| The thesis's speed increase generalises to `N` | empty feasible set 73.25% -> 0.50% at `N = 32`; flown, it never fires at `d_sens = 10 m` and removes 22 collisions in 80 runs at 3.5 m |
| Searching the whole sphere buys little over Jenie's twelve planes | 0 cases in 400 at `N <= 8` where twelve planes fail and the sphere succeeds; median extra turn 0.03-0.12 deg |
| ...but a great deal over I-3DVO's single plane | 21/400 at `N = 4` and 50/400 at `N = 8` where the thesis's own rule finds no escape and the sphere does; median extra turn 4 / 9 / 20 deg at `N = 4 / 8 / 16` |
| ~~The rigid-body ownship does not defeat it, if it re-plans~~ **— CORRECTED 2026-08-02, the row was wrong** | The 0 collisions in 480 stand, but the attribution did not. `experiment_dynamic_ownship` runs at the `multi/` default `margin = 0.5`, so re-planning was getting credit the margin had earned. With the margin removed and everything else held, the same class of ownship collides **80/80** in converging traffic (`results/multi/MARGIN_RATE.md`). Replaced by the row below. |
| **The margin and the re-planning rate are complements — neither is sufficient** | rigid-body ownship, converging traffic, `n = 80`. Moderate density: no margin at 20 Hz **80/80**; `margin = 0.5` commit-once **80/80**; both **1/80**. Repeated at the sparse density, where the baseline is not saturated: **36/80**, **80/80**, **0/80** — so re-planning alone helps but is not enough, and a margin alone does not help at all |
| A manoeuvre-scaled margin `μ = τ‖Δv‖` is **not** an improvement on a constant | `const 0.50 m` matches or beats `scaled τ = 0.43` at every decision rate (1 vs 7, 0 vs 33, 2 vs 78, tied commit-once), and at `N = 1` on Chapter 2's population no margin arm beats the baseline except where the cell is already unreachable (`results/chapter2/LAG_MARGIN.md`) |
| The speed ladder repairs what the margin costs, on **every** axis | with `const 0.50`, `n = 80`: infeasible cycles 14/35/30 → **0** at 20/4/1 Hz, residual collisions 1/0/2 → **0**, at a *slightly smaller* median turn and *larger* clearance. Where it is not needed (sparse density) the two arms are identical to four decimals — the ladder never fires |
| **Recommended configuration** | a margin, re-planning, and the speed ladder together. `multi/policy.py`'s `speed_gains=(1.0,)` default is **deliberately not changed**: it is bit-identical to the pre-ladder behaviour and the tables above depend on it |
| Reciprocity degrades safety with fleet size | 16 vehicles all avoiding: 9/40 collisions vs 1/40 control, 5th-pct 0.66 m vs 1.42 m, 456 reversals vs 7 |
| In closed loop the search set stops mattering | sphere, 12 planes and I-3DVO's 1 plane indistinguishable over 900 encounters |
| **The sampled search is not just adequate, it is essentially optimal** | an exact-in-azimuth solver (closed-form arc endpoints, 0 disagreements with dense sampling in 400,000 samples) beats the shipped 4096-point lattice by **0.02-0.08 deg** of median turn at `N = 1..32`, and a 65536-point lattice never beats the exact solver. So search breadth *and* search exactness are both measured not to matter (`results/multi/EXACT.md`) |
| ...and the exact solver is not worth flying | 9.2x slower at `N = 1` rising to 24.7x at `N = 32`; and the fallback claim that the lattice reports spurious empty feasible sets is unsupported at 0 in 900 encounters |
| It costs 5-40x the thesis's 0.1 ms | 0.55 ms/decision at `N = 1`, 3.95 at `N = 32` on this desktop; a 4096-point sweep against a closed form |
| The default margin does not survive the thesis's measured position error | at sigma = 1 m, 6 collisions in 200 at `mu = 0.5`; 0 at `mu = 1.0` |
| The upward-only escape (D2) is a modest cost, and the speed ladder recovers it | 0.26% of feasible encounters lost at `N = 1`, 9.5% at `N = 16`; with the ladder, feasible 400/400 up to `N = 8` |

## What the literature review changed

`results/multi/literature.md` (30 verified references) established that the
parent 3DVO method of Jenie et al. 2016 -- the thesis's reference [27] -- already
handled several intruders in 3D, non-cooperatively, speed-preserving and
minimum-turn. The multi-intruder capability was **lost** when the thesis replaced
the twelve-plane search with its single closed-form optimal plane. The paper now
says so in the abstract, in a related-work section, and in the conclusion, and
`experiment_plane_family` measures the difference rather than asserting it. Two
of the paper's results are consequently deflationary and are labelled as such.

**Settled 2026-08-02, and it bounds what may be claimed next.** Two primary
sources were read in full rather than from their abstracts, because
`paper/DIRECTIONS.md` made a proposed direction conditional on each:

- **`guy2009clearpath` does not admit a fixed-speed constraint.** Its objective
  is Euclidean deviation from a desired velocity with `‖v‖` free; its exactness
  lemma depends on that; it meets extra velocity bounds by *removing the
  furthest agent* and re-solving; and its polynomial-time claim is stated for
  "dimensionality of the constraints ... two in our case", with 3-D given one
  sentence and no formulation. So an exact solver over a union of velocity
  obstacles is **not** new — ClearPath is that, in the plane, with speed free —
  and the only defensible claim is the exact **constant-speed** case.
- **`durand2018csorca` is the closest constant-speed prior art and is now
  cited.** Planar, reciprocal, half-plane linearised; its own conclusion names
  vertical manoeuvres as future work and says they will *not* be combined with
  horizontal ones. It also concedes that when its semi-plane intersection is
  empty the relaxed convex set "does not guarantee a conflict free maneuver
  anymore" — which argues for an exact non-convex feasible set better than any
  measurement of ours.

Quotations and the full argument: `results/multi/literature.md`.

**Simulation only.** Nothing here has been flown. The `N = 1` agreement is against
`i3dvo`, which reproduces 47 recorded 2021 runs bit-exactly, and that is the
strongest available claim short of new flights. Section 7 of the paper lists the
rest of the limits: no speed increase, perfect state information, non-reactive
intruders, and short sensing distances excluded by design.
