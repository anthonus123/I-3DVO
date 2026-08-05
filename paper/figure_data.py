"""Per-run data for the preprint's figures.

    python3 -m paper.figure_data --runs 200      # the figure data, ~5 min
    python3 -m paper.figure_data --worked       # the worked example, seconds

`sim/experiment_projected.py` records only per-cell summaries. The figures need
the distributions behind them, so this driver reuses that harness's own worker
functions -- same seeds, same arms, same law -- and keeps every run.

It is a data dump, not a new experiment: the cell summaries it recomputes match
`results/chapter2/projected_n200.json` (verified 2026-08-05, cell for cell), and
`--worked` prints every quantity of the preprint's Section 5.4 including its
Table 1, so no number in that section is typed by hand either.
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
                                      sample_population, settle_seconds)
from sim.integrator import DYNAMIC, simulate
from sim.velocity_obstacle import METHOD_OPTIMAL, escape_velocity_ch2
from i3dvo.velocity_obstacle import Params, cone

ARMS = ("eq232", "projected_floor", "always90")

# The encounter carried through Section 5.4 of the preprint: index into the
# d_sens = 4 m population, chosen because its fixed point is interior, so the
# iteration takes more than one step.
WORKED = (4.0, 33)


def worked_example(grid):
    """Print every quantity of the preprint's worked example, Table 1 included.

    Nothing here is typed into the paper by hand: the same `sim/` calls the
    Monte Carlo uses produce the cone, the plane, the settling time and the
    iterates.
    """
    d_sens, index = WORKED
    scenario = sample_population(200, d_sens)[index]
    params = Params(rpz=1.0, n_vertices=100, d_sens=d_sens)

    x_own0 = np.array([-10.0, 0.0, 0.0])
    v_own = np.array([1.0, 0.0, 0.0])
    v_int = scenario.v_int

    # Detection: both vehicles reach the origin at t = 10 s, so the separation
    # shrinks linearly and the instant it first falls inside d_sens is exact.
    t_det = 10.0 * (1.0 - d_sens * (1 - 1e-9)
                    / np.linalg.norm(scenario.x_int - x_own0))
    x_own = x_own0 + v_own * t_det
    x_int = scenario.x_int + v_int * t_det

    c = cone(x_own, x_int, params)
    base = escape_velocity_ch2(x_own, v_own, x_int, v_int, params,
                               METHOD_OPTIMAL)
    dx, dv = x_int - x_own, v_int - v_own
    t_cpa = -float(dx @ dv) / float(dv @ dv)

    print(f"x_i(0) = {np.round(scenario.x_int, 3)}  "
          f"v_i = {np.round(v_int, 3)}")
    print(f"detection at t = {t_det:.3f} s: "
          f"x_o = {np.round(x_own, 3)}  x_i = {np.round(x_int, 3)}")
    print(f"d_oi = {c.d_oi:.3f} m  theta = {np.degrees(c.theta):.2f} deg  "
          f"psi = {np.degrees(c.psi):.2f} deg")
    print(f"d_vo = {c.d_vo:.3f} m  r_vo = {c.r_vo:.3f} m  "
          f"alpha_vo = {np.degrees(c.alpha_vo):.3f} deg")
    print(f"phi = {np.degrees(base.phi):.3f} deg  conic = {base.conic}  "
          f"k = {base.gain}")
    print(f"chi(0) = {np.degrees(2 * abs(base.turn_angle) - np.pi / 2):.3f} deg"
          f"   eq (2.32) commands {np.degrees(abs(base.turn_angle)):.3f} deg")
    print(f"|v_o - v_i| = {np.linalg.norm(v_own - v_int):.3f} m/s   "
          f"t_budget = {(d_sens - params.rpz) / np.linalg.norm(v_own - v_int):.3f} s"
          f"   t_cpa = {t_cpa:.3f} s")

    print("\n  k   eps_k     t_s    d_oi(t_s)  alpha_vo(t_s)   eps_k+1")
    sign = 1.0 if base.turn_angle >= 0 else -1.0
    magnitude = abs(base.turn_angle)
    for k in range(1, 5):
        t_s = settle_seconds(grid, sign * magnitude, base.phi)
        advanced = cone(x_own + v_own * t_s, x_int + v_int * t_s, params)
        solution = escape_velocity_ch2(x_own + v_own * t_s, v_own,
                                       x_int + v_int * t_s, v_int, params,
                                       METHOD_OPTIMAL)
        demand = 2 * abs(solution.turn_angle) - np.pi / 2
        grown = max(magnitude, abs(demand))
        print(f" {k}  {np.degrees(magnitude):7.3f} {t_s:7.3f} "
              f"{advanced.d_oi:9.3f} {np.degrees(advanced.alpha_vo):13.3f}"
              f" {np.degrees(grown):9.3f}")
        converged = grown - magnitude <= np.radians(0.5)
        magnitude = grown
        if converged or magnitude >= np.pi / 2:
            break
    print(f"\ncommanded {np.degrees(magnitude):.3f} deg, settling "
          f"{settle_seconds(grid, sign * magnitude, base.phi):.3f} s "
          f"against t_cpa {t_cpa:.3f} s")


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
    parser.add_argument("--worked", action="store_true",
                        help="print the preprint's worked example and exit")
    args = parser.parse_args()

    started = time.time()
    grid, cached = cached_table()
    print(f"settling table {'reused' if cached else 'built'}: {grid.shape}")

    if args.worked:
        worked_example(grid)
        return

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
