"""CLI for the Chapter 2 Monte Carlo.

    python3 -m sim.run_mc --runs 500 --workers 8 --out results/table_2_2.json

`--runs` defaults to 20 so the command is a smoke test unless the full 500 of
Section 2.4 is asked for explicitly. Results are written as JSON with the seed
and the date, so a number can be quoted as *measured, this machine, this date*
rather than blurred with the thesis's printed table.
"""

import argparse
import datetime
import json
import multiprocessing
import os
import sys

from i3dvo.velocity_obstacle import Params

from .integrator import REPLAN_GATE
from .monte_carlo import (SENSING_DISTANCES, cell_jobs, format_table, run_cell)


def _worker(job):
    return run_cell(*job)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", type=int, default=20,
                        help="encounters per cell (Section 2.4 used 500)")
    parser.add_argument("--workers", type=int, default=1,
                        help="parallel processes; cells are independent")
    parser.add_argument("--seed", type=int, default=20260727,
                        help="base seed; cells at one sensing distance share it")
    parser.add_argument("--sensing", type=float, nargs="+",
                        default=list(SENSING_DISTANCES),
                        help="sensing distances to sweep [m]")
    parser.add_argument("--rpz", type=float, default=1.0,
                        help="protected-zone radius [m]")
    parser.add_argument("--vertices", type=int, default=100,
                        help="n_vert, vertices per conic section")
    parser.add_argument("--replan-gate", type=float, default=REPLAN_GATE,
                        help="ode4.m uses 1e-5; use inf to re-plan every step")
    parser.add_argument("--velocity-saturation", type=float, default=None,
                        help="hold both columns at this velocity-loop limit; "
                             "default keeps main.m's per-method 3 / 10 (D15)")
    parser.add_argument("--out", default=None, help="write results as JSON here")
    args = parser.parse_args(argv)

    params = Params(rpz=args.rpz, n_vertices=args.vertices)
    jobs = list(cell_jobs(args.runs, params, args.seed,
                          sensing_distances=args.sensing,
                          replan_gate=args.replan_gate,
                          velocity_saturation=args.velocity_saturation))

    started = datetime.datetime.now()
    if args.workers > 1:
        with multiprocessing.Pool(args.workers) as pool:
            cells = pool.map(_worker, jobs)
    else:
        cells = [_worker(job) for job in jobs]
    elapsed = (datetime.datetime.now() - started).total_seconds()

    print(f"Collisions out of n_mc = {args.runs} per cell "
          f"(seed {args.seed}, {elapsed:.0f} s)")
    print()
    print(format_table(cells, sensing_distances=args.sensing))
    print()
    for cell in cells:
        low, high = cell.wilson_interval
        clearance = ("n/a" if cell.min_clearance is None
                     else f"{cell.min_clearance:.2f} m")
        print(f"  {cell.column:>15s} d_sens={cell.d_sens:>4.0f}  "
              f"{cell.collisions:>4d}/{cell.n_mc}  "
              f"[{low:.3f}, {high:.3f}] 95% Wilson  "
              f"min_clearance={clearance}  "
              f"speed-up runs={cell.gain_runs}  unsolved={cell.degenerate_runs}")

    if args.out:
        directory = os.path.dirname(args.out)
        if directory:
            os.makedirs(directory, exist_ok=True)
        payload = {
            "generated": started.isoformat(timespec="seconds"),
            "machine": os.uname().nodename,
            "python": sys.version.split()[0],
            "seed": args.seed,
            "n_mc": args.runs,
            "params": {"rpz": args.rpz, "n_vertices": args.vertices,
                       "replan_gate": args.replan_gate,
                       "velocity_saturation": args.velocity_saturation},
            "cells": [vars(cell) for cell in cells],
        }
        with open(args.out, "w") as handle:
            json.dump(payload, handle, indent=2)
        print(f"\nwrote {args.out}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
