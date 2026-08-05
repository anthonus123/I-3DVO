"""Is the planning margin a substitute for re-planning, or an addition to it?

    python3 -m multi.experiment_margin_rate --runs 80 --workers 8

The amended kill experiment of `results/multi/MARGIN_CRITERION.md` §A. The
original design held the decision period at 20 Hz and swept only the margin,
which the calibration showed is exactly where the margin cannot matter: a 20 Hz
loop re-plans from the displaced state it has actually reached, so its peak
required inflation is `0.117 m` against `rpz = 1 m`. Sweeping the margin there
could only ever have returned "a constant wins", as an artefact of the rate.

So the decision period is the other axis, and the two kill conditions live at
its two ends:

- **at 20 Hz every margin arm must converge**, or the substitution finding of
  §A is wrong; and
- **at long periods the scaled arm must separate from every constant**, with no
  single constant matching it at both ends -- or the scaling claim is dead and
  the honest report is that re-planning is the whole story.

`commit-once` (`replan=False`) is the far end of the axis and is Chapter 2's
`ode4.m` gate in kind: one escape commanded per run, never corrected.

## Scoping, decided before any row existed

The full grid -- four decision periods x ten margin arms x four densities -- is
about 13,000 rigid-body runs and does not fit in a session. It is split rather
than thinned, and the split follows the kill conditions:

- **the rate grid** carries the whole decision-period x margin-arm design at the
  one density the calibration confirmed has headroom (`count = 16`,
  `d_sens = 6 m`, where it collided at `t = 9.27 s` with no margin at all).
  This is where both kill conditions are decided.
- **the density grid** carries the four criterion densities at three arms --
  none, the headline scaled arm, and the constant nearest its peak -- and exists
  for the mechanism check (turn IQR against density) and for the
  over-conservatism reading at the sparse end.

Nothing is dropped from the criterion; the two grids together cover every arm
and every density it names. The one thing not run is their full product.

## The two follow-up sweeps (`--sweep`), added 2026-08-04

`margin_rate_sparse.json` and `margin_rate_ladder.json` carry the results the
write-up leans on hardest -- the 2x2 at the density where nothing saturates,
and the ladder's repair of what a constant margin costs -- and were originally
produced by ad-hoc calls rather than by this file's `main()`. They landed as
bare JSON lists with no provenance header and no command that regenerated
them. `--sweep sparse-2x2` and `--sweep ladder` reproduce exactly those cell
sets, with the header.

The seed convention is the one `jobs` already uses and was confirmed rather
than assumed: every cell the two files share with the main sweep (three in the
sparse file, three in the ladder file) agrees with it exactly, which pins the
sparse grid to `SEED + 4` and the moderate grid to `SEED`.
"""

import argparse
import json
import multiprocessing
import platform
import time

import numpy as np

from sim.experiment_lag_margin import velocity_time_constant

from .dynamic_stream import run_dynamic_stream
from .stream import sample_stream

SEED = 20260801

# `tau` is measured from the same dynamics the sweep flies, never tuned. The
# criterion forbids this becoming a swept parameter; it is read once, here.
MEASURED_TAU = 0.43

# (label, fixed_margin, lag_tau, speed_gains)
ARMS = (
    ("none", 0.00, 0.00, (1.0,)),
    ("const 0.05", 0.05, 0.00, (1.0,)),
    ("const 0.10", 0.10, 0.00, (1.0,)),
    ("const 0.15", 0.15, 0.00, (1.0,)),
    ("const 0.25", 0.25, 0.00, (1.0,)),
    ("const 0.50", 0.50, 0.00, (1.0,)),
    ("scaled tau=0.25", 0.00, 0.25, (1.0,)),
    ("scaled tau=0.43", 0.00, 0.43, (1.0,)),
    ("scaled tau=0.60", 0.00, 0.60, (1.0,)),
    ("scaled tau=0.43 + ladder", 0.00, 0.43, (1.0, 2.0, 3.0)),
)

# (label, decision_period, replan). `None` is commit-once: one escape per run.
RATES = (
    ("20 Hz", 0.05, True),
    ("4 Hz", 0.25, True),
    ("1 Hz", 1.00, True),
    ("commit-once", 0.05, False),
)

# (label, count, d_sens, spawn_range) -- the criterion's table, unchanged.
DENSITIES = (
    ("sparse", 4, 10.0, 12.0),
    ("moderate", 16, 6.0, 7.0),
    ("dense", 48, 4.0, 5.0),
    ("very dense", 96, 3.5, 4.0),
)

# The density the calibration confirmed has headroom; the rate grid runs here.
RATE_GRID_DENSITY = DENSITIES[1]

# The three arms the density grid carries, by label.
DENSITY_GRID_ARMS = ("none", "scaled tau=0.43", "const 0.10")


def run_cell(job):
    """One (density, rate, arm) cell. Top level, for the Pool."""
    (label, count, d_sens, spawn_range), rate, arm, runs, seed = job
    rate_label, period, replan = rate
    arm_label, fixed_margin, lag_tau, gains = arm

    rng = np.random.default_rng(seed)

    collisions, infeasible_runs = 0, 0
    minima, turns, applied, engagements = [], [], [], []
    for _ in range(runs):
        stream = sample_stream(rng, count=count, t_final=40.0,
                               spawn_range=spawn_range)
        outcome = run_dynamic_stream(stream, d_sens=d_sens, replan=replan,
                                     fixed_margin=fixed_margin, lag_tau=lag_tau,
                                     speed_gains=gains, decision_period=period)
        collisions += int(outcome.collided)
        infeasible_runs += int(outcome.infeasible_decisions > 0)
        engagements.append(outcome.engagements)
        turns.extend(np.degrees(outcome.turns))
        applied.extend(outcome.margins)
        if np.isfinite(outcome.min_separation):
            minima.append(outcome.min_separation)

    def percentile(values, q):
        return round(float(np.percentile(values, q)), 4) if values else None

    return {
        "density": label, "count": count, "d_sens": d_sens,
        "rate": rate_label, "decision_period": period, "replan": replan,
        "arm": arm_label, "fixed_margin": fixed_margin, "lag_tau": lag_tau,
        "ladder": list(gains), "runs": runs,
        "collisions": collisions,
        "runs_with_infeasible_cycle": infeasible_runs,
        "min_separation_p5": percentile(minima, 5),
        "min_separation_median": percentile(minima, 50),
        "turn_median_deg": percentile(turns, 50),
        "turn_iqr_deg": (round(percentile(turns, 75) - percentile(turns, 25), 4)
                         if turns else None),
        "margin_mean": round(float(np.mean(applied)), 4) if applied else 0.0,
        "margin_max": round(float(np.max(applied)), 4) if applied else 0.0,
        "engagements_median": int(np.median(engagements)) if engagements else 0,
    }


# The ladder arm the follow-up sweep adds. Deliberately NOT in `ARMS`: that
# tuple drives `jobs`, and appending to it would move the main sweep's numbers.
LADDER_ARM = ("const 0.50 + ladder", 0.50, 0.00, (1.0, 2.0, 3.0))

# The arms of the sparse 2x2, by label, in the order the write-up reports them.
SPARSE_2X2_ARMS = ("none", "const 0.10", "const 0.50", "scaled tau=0.43")


def _density(label):
    for density in DENSITIES:
        if density[0] == label:
            return density
    raise ValueError(label)


def _arm(label):
    for arm in ARMS:
        if arm[0] == label:
            return arm
    raise ValueError(label)


def jobs_sparse_2x2(runs, seed=SEED):
    """The margin x re-planning 2x2 at the density where nothing saturates.

    Sparse is not the rate grid's density, so it takes `jobs`'s density-grid
    seed offset -- which the three cells shared with the main sweep confirm.
    """
    sparse = _density("sparse")
    for rate in (RATES[0], RATES[3]):          # 20 Hz and commit-once
        for label in SPARSE_2X2_ARMS:
            yield (sparse, rate, _arm(label), runs, seed + sparse[1])


def jobs_ladder(runs, seed=SEED):
    """`const 0.50` against `const 0.50 + ladder`, the gap a reviewer will ask about.

    The moderate rows are the rate grid's own density and so take the plain
    seed; the sparse pair takes the density-grid offset, as above.
    """
    moderate = _density("moderate")
    for rate in RATES[:3]:                     # 20, 4, 1 Hz -- not commit-once
        for arm in (_arm("const 0.50"), LADDER_ARM):
            yield (moderate, rate, arm, runs, seed)

    sparse = _density("sparse")
    for arm in (_arm("const 0.50"), LADDER_ARM):
        yield (sparse, RATES[0], arm, runs, seed + sparse[1])


def jobs(runs, seed=SEED):
    """The two grids of the scoping note, in one flat list for the Pool."""
    for rate in RATES:
        for arm in ARMS:
            yield (RATE_GRID_DENSITY, rate, arm, runs, seed)

    twenty_hz = RATES[0]
    for density in DENSITIES:
        for arm in ARMS:
            if arm[0] in DENSITY_GRID_ARMS:
                # Already covered by the rate grid at 20 Hz.
                if density is not RATE_GRID_DENSITY:
                    yield (density, twenty_hz, arm, runs, seed + density[1])


def report_cells(cells):
    """Flat listing, for the follow-up sweeps that are not the main grid."""
    width = max(len(c["arm"]) for c in cells)
    print(f"\ncollisions per {cells[0]['runs']}, rigid-body ownship, "
          f"converging traffic\n")
    print(f"{'density':>10}  {'arm':>{width}}  {'rate':>12}  "
          f"{'coll':>5}  {'infeasible':>10}")
    for cell in cells:
        print(f"{cell['density']:>10}  {cell['arm']:>{width}}  "
              f"{cell['rate']:>12}  {cell['collisions']:>5d}  "
              f"{cell['runs_with_infeasible_cycle']:>10d}")


def report(cells, flat=False):
    """`flat` for the follow-up sweeps: they are not the arm x rate grid, and
    the ladder one carries an arm that is deliberately absent from `ARMS`."""
    if flat:
        report_cells(cells)
        return
    rate_cells = [c for c in cells if c["density"] == RATE_GRID_DENSITY[0]]
    labels = [a[0] for a in ARMS]
    width = max(len(label) for label in labels)

    print(f"\ncollisions per {rate_cells[0]['runs']}, rigid-body ownship, "
          f"converging traffic at {RATE_GRID_DENSITY[0]} density\n")
    print(f"{'margin arm':>{width}} " + "".join(f"{r[0]:>14}" for r in RATES))
    for label in labels:
        row = f"{label:>{width}} "
        for rate_label, _, _ in RATES:
            cell = next((c for c in rate_cells if c["arm"] == label
                         and c["rate"] == rate_label), None)
            row += f"{cell['collisions']:>14d}" if cell else f"{'--':>14}"
        print(row)

    print("\nmechanism check -- commanded turn IQR by density (20 Hz)\n")
    for label, _, _, _ in DENSITIES:
        cell = next((c for c in cells if c["density"] == label
                     and c["arm"] == "none" and c["rate"] == "20 Hz"), None)
        if cell:
            print(f"  {label:>12}  IQR {cell['turn_iqr_deg']:>7} deg   "
                  f"median {cell['turn_median_deg']:>7} deg")


SWEEPS = {
    "main": (jobs, "results/multi/margin_rate.json"),
    "sparse-2x2": (jobs_sparse_2x2, "results/multi/margin_rate_sparse.json"),
    "ladder": (jobs_ladder, "results/multi/margin_rate_ladder.json"),
}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", type=int, default=80)
    parser.add_argument("--workers", type=int, default=1)
    parser.add_argument("--sweep", choices=sorted(SWEEPS), default="main")
    parser.add_argument("--out", default=None,
                        help="defaults to the chosen sweep's committed path")
    args = parser.parse_args(argv)

    build, default_out = SWEEPS[args.sweep]
    out = args.out or default_out

    tau = velocity_time_constant()
    print(f"measured tau = {tau:.2f} s; headline arm uses {MEASURED_TAU}")
    if abs(tau - MEASURED_TAU) > 0.005:
        print("MEASURED TAU HAS MOVED -- the criterion forbids reading this "
              "sweep until that is explained.")

    started = time.time()
    todo = list(build(args.runs))
    if args.workers > 1:
        with multiprocessing.Pool(args.workers) as pool:
            cells = pool.map(run_cell, todo)
    else:
        cells = [run_cell(job) for job in todo]

    results = {
        "generated": time.strftime("%Y-%m-%dT%H:%M:%S"),
        "machine": platform.node(),
        "python": platform.python_version(),
        "seed": SEED,
        "sweep": args.sweep,
        "runs_per_cell": args.runs,
        "measured_tau_s": tau,
        "criterion": "results/multi/MARGIN_CRITERION.md",
        "cells": cells,
        "elapsed_s": round(time.time() - started, 1),
    }

    with open(out, "w") as sink:
        json.dump(results, sink, indent=2)
        sink.write("\n")

    report(cells, flat=args.sweep != "main")
    print(f"\n{out} ({results['elapsed_s']} s)")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
