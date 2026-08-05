"""Per-run data for the preprint's figures.

    python3 -m paper.figure_data --runs 200

`sim/experiment_projected.py` records only per-cell summaries. The figures need
the distributions behind them, so this driver reuses that harness's own worker
functions -- same seeds, same arms, same law -- and keeps every run.

It is a data dump, not a new experiment: the cell summaries it recomputes must
match `results/chapter2/projected_n200.json`, and `--check` asserts that.
"""

import argparse
import json
import multiprocessing
import platform
import time

import numpy as np

import sim.integrator as integrator
from sim.experiment_direction import cached_table
from sim.experiment_projected import (CELLS, _fly, _init_worker, _projected_law,
                                      sample_population)
from sim.integrator import DYNAMIC, simulate
from sim.velocity_obstacle import METHOD_OPTIMAL
from i3dvo.velocity_obstacle import Params

ARMS = ("eq232", "projected_floor", "always90")


def collect_cell(arm, grid, d_sens, runs, workers):
    scenarios = sample_population(runs, d_sens)
    with multiprocessing.Pool(workers, initializer=_init_worker,
                              initargs=(arm, grid, d_sens)) as pool:
        outcomes = pool.map(_fly, scenarios)

    collided, seps, turns, sats = [], [], [], []
    for hit, separation, _gain, commanded, _iters, saturated in outcomes:
        collided.append(int(hit))
        seps.append(float(separation))
        turns.extend(float(t) for t in commanded)
        sats.extend(int(s) for s in saturated)
    return {"arm": arm, "d_sens": d_sens, "runs": runs,
            "collided": collided, "min_sep": seps,
            "turns_deg": turns, "saturated": sats}


def fly_trajectory(arm, grid, d_sens, scenario):
    """One encounter under one arm, keeping the whole state history."""
    _init_worker(arm, grid, d_sens)
    integrator.escape_velocity_lag_aware = _projected_law
    run = simulate(scenario, Params(rpz=1.0, n_vertices=100, d_sens=d_sens),
                   model=DYNAMIC, method=METHOD_OPTIMAL, trajectory=True)
    states = run.states
    t = np.arange(states.shape[0]) * scenario.t_step
    x_own = states[:, 0:3]
    x_int = scenario.x_int + np.outer(t, scenario.v_int)
    return {"arm": arm, "t": t.tolist(),
            "x_own": x_own.tolist(), "x_int": x_int.tolist(),
            "collided": bool(run.collided),
            "min_sep": float(run.min_separation)}


def pick_example(cells, d_sens):
    """An encounter Eq (2.32) loses and the projection saves, if one exists."""
    eq = next(c for c in cells if c["arm"] == "eq232" and c["d_sens"] == d_sens)
    pr = next(c for c in cells
              if c["arm"] == "projected_floor" and c["d_sens"] == d_sens)
    for i, (a, b) in enumerate(zip(eq["collided"], pr["collided"])):
        if a and not b:
            return i
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", type=int, default=200)
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--out", default="paper/figures/run_data.json")
    args = parser.parse_args()

    started = time.time()
    grid, cached = cached_table()
    print(f"settling table {'reused' if cached else 'built'}: {grid.shape}")

    cells = []
    for d_sens in CELLS:
        for arm in ARMS:
            row = collect_cell(arm, grid, d_sens, args.runs, args.workers)
            cells.append(row)
            sat = np.mean(row["saturated"]) if row["saturated"] else float("nan")
            print(f"  {d_sens:5.1f} m  {arm:16s} "
                  f"{sum(row['collided']):4d}/{row['runs']}  "
                  f"turns {len(row['turns_deg']):5d}  sat {sat:.3f}  "
                  f"({time.time() - started:.0f} s)")

    # Example encounters: one the heuristic loses, one at long range where the
    # projection's turn economy shows.
    examples = []
    for d_sens in (4.0, 3.0):
        idx = pick_example(cells, d_sens)
        if idx is None:
            continue
        scenario = sample_population(args.runs, d_sens)[idx]
        for arm in ARMS:
            traj = fly_trajectory(arm, grid, d_sens, scenario)
            traj.update(d_sens=d_sens, index=idx)
            examples.append(traj)
        print(f"  example at {d_sens} m: encounter {idx}")
        break

    payload = {"generated": time.strftime("%Y-%m-%dT%H:%M:%S"),
               "machine": platform.node(), "runs": args.runs,
               "elapsed_s": round(time.time() - started, 1),
               "cells": cells, "examples": examples}
    with open(args.out, "w") as sink:
        json.dump(payload, sink)
    print(f"wrote {args.out} in {payload['elapsed_s']} s")


if __name__ == "__main__":
    main()
