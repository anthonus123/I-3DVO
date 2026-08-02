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


def report(cells):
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


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", type=int, default=80)
    parser.add_argument("--workers", type=int, default=1)
    parser.add_argument("--out", default="results/multi/margin_rate.json")
    args = parser.parse_args(argv)

    tau = velocity_time_constant()
    print(f"measured tau = {tau:.2f} s; headline arm uses {MEASURED_TAU}")
    if abs(tau - MEASURED_TAU) > 0.005:
        print("MEASURED TAU HAS MOVED -- the criterion forbids reading this "
              "sweep until that is explained.")

    started = time.time()
    todo = list(jobs(args.runs))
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
        "runs_per_cell": args.runs,
        "measured_tau_s": tau,
        "criterion": "results/multi/MARGIN_CRITERION.md",
        "cells": cells,
        "elapsed_s": round(time.time() - started, 1),
    }

    with open(args.out, "w") as sink:
        json.dump(results, sink, indent=2)
        sink.write("\n")

    report(cells)
    print(f"\n{args.out} ({results['elapsed_s']} s)")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
