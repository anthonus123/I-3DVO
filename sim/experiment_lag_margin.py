"""Does planning against the vehicle's own lag fix Chapter 2's dynamic column?

    python3 -m sim.experiment_lag_margin --runs 200 --workers 8

The kill experiment for direction B of `paper/DIRECTIONS.md`, and it is set up
to be able to fail. `results/chapter2/README.md` measured the gap this is aimed
at: the escape velocities are right -- a kinematic ownship clears 0/500 at every
sensing distance -- and the dynamic ownship flying the same velocities collides
245/500 at `d_sens = 4` m. `sim/lag_margin.py` derives the margin that gap
implies, `mu = tau*||dv||`, and this measures whether it closes it.

Three things are swept together, because only the comparison decides anything:

- **baseline**: the law as the thesis has it, `tau = 0`. It is the validity
  gate, and the check is *bit-level*, not "agrees within noise": at `n = 200`
  on `cell_seed(d)` the encounters are a prefix of the published 500-run cells,
  so `monte_carlo.run_cell` must return the **identical** collision count.
  `tests/test_lag_margin.py` pins that. If it fails, something other than the
  margin differs between the two call paths and every row here is suspect.
- **lag**: the derived margin at several `tau`, one of which is the ownship's
  own measured time constant.
- **constant**: a fixed margin of comparable size. **This is the control that
  matters.** If a tuned constant does as well, then the manoeuvre-scaled form is
  decoration and the honest report says so. A reviewer would ask for exactly
  this, and it is cheaper to run it than to argue.

`d_sens = 10` m is in the sweep as the over-conservatism check: a margin that
fixes short sensing by turning early and hard everywhere is not an improvement,
and the long-range cells are where that would show.
"""

import argparse
import json
import multiprocessing
import platform
import time

import numpy as np

from i3dvo.velocity_obstacle import Params

from .dynamics import (STATE_DYN, dynamic_derivative, rebuild_dcm,
                       rotm_to_euler_xyz)
from .integrator import DYNAMIC, KINEMATIC, simulate
from .pid import chapter2_gains
from .monte_carlo import SENSING_DISTANCES
from .scenario import sample_encounter
from .velocity_obstacle import METHOD_OPTIMAL

SEED = 20260727
# A subset of `SENSING_DISTANCES`; 8 m adds nothing here, since nothing
# collides above 6 m in any column.
SENSING = (10.0, 6.0, 4.0, 3.0, 2.0)

# The configurations, as (label, lag_tau, plan_margin).
CONFIGURATIONS = (
    ("baseline", 0.0, 0.0),
    ("lag tau=0.25", 0.25, 0.0),
    ("lag tau=0.50", 0.50, 0.0),
    ("lag tau=1.00", 1.00, 0.0),
    ("const 0.25 m", 0.0, 0.25),
    ("const 0.50 m", 0.0, 0.50),
    ("const 0.75 m", 0.0, 0.75),
    ("const 1.00 m", 0.0, 1.00),
    ("const 1.25 m", 0.0, 1.25),
)


def velocity_time_constant(saturation=3.0, step=0.005):
    """Fit the ownship's velocity lag from its own step response.

    Not assumed at 1 s: `results/chapter2/` reports "~1 s" from a different
    measurement, and the margin is proportional to this number, so it is
    re-measured here from the same dynamics the sweep flies. Returns the time
    at which the velocity error has fallen to 1/e, which is `tau` exactly for a
    first-order response and the right summary for one that is not.
    """
    y = np.zeros(STATE_DYN)
    y[3:6] = [1.0, 0.0, 0.0]
    y[6:12] = np.reshape(np.identity(3)[:, 0:2], 6, order="F")
    y[15:18] = [50.0, 0.0, 0.0]

    controller = chapter2_gains(step, saturation)
    target = np.array([0.4, 0.9, 0.0])
    target = target / np.linalg.norm(target)
    initial = float(np.linalg.norm(y[3:6] - target))

    for i in range(1, int(round(10.0 / step)) + 1):
        s1 = dynamic_derivative(y, controller)
        s2 = dynamic_derivative(y + step * s1 / 2, controller)
        s3 = dynamic_derivative(y + step * s2 / 2, controller)
        s4 = dynamic_derivative(y + step * s3, controller)
        y = y + step * (s1 + 2 * s2 + 2 * s3 + s4) / 6
        controller.update(target, y[3:6],
                          rotm_to_euler_xyz(rebuild_dcm(y[6:12])))
        if float(np.linalg.norm(y[3:6] - target)) / initial < np.exp(-1.0):
            return i * step

    return None


def run_cell(job):
    """One (sensing distance, configuration) cell. Top level, for the Pool."""
    d_sens, label, lag_tau, plan_margin, runs, seed, model = job

    params = Params(rpz=1.0, d_sens=d_sens, buffer_rate=2.0)
    rng = np.random.default_rng(seed)

    collisions = 0
    clearances = []
    gains = 0
    for _ in range(runs):
        run = simulate(sample_encounter(rng), params, method=METHOD_OPTIMAL,
                       model=model, lag_tau=lag_tau, plan_margin=plan_margin)
        collisions += int(run.collided)
        gains += int(run.max_gain > 1)
        if not run.collided:
            clearances.append(run.min_separation)

    return {"d_sens": d_sens, "configuration": label, "lag_tau": lag_tau,
            "plan_margin": plan_margin, "model": model, "runs": runs,
            "collisions": collisions, "gain_runs": gains,
            "min_clearance": min(clearances) if clearances else None}


def cell_seed(d_sens, seed=SEED):
    """The seed `results/table_2_2.json` used at this sensing distance.

    Keyed off the position in `sim.monte_carlo.SENSING_DISTANCES`, NOT off the
    position in whatever list this experiment happens to sweep. `cell_jobs`
    derives its per-distance seed as `seed + i` over the canonical tuple, so a
    sweep that omits 8 m and indexes its own list draws different encounters and
    its baseline arm silently stops reproducing the published cells. Caught
    before reading the first result, and it is exactly the kind of mismatch that
    would have been read as "the margin changed the baseline".
    """
    if d_sens in SENSING_DISTANCES:
        return seed + SENSING_DISTANCES.index(d_sens)

    return seed + len(SENSING_DISTANCES)


def jobs(runs, sensing, seed=SEED):
    for d_sens in sensing:
        for label, tau, margin in CONFIGURATIONS:
            yield (d_sens, label, tau, margin, runs, cell_seed(d_sens, seed), DYNAMIC)
        # The kinematic ownship is the zero-lag ceiling; it is what says the
        # escape directions were never the problem.
        yield (d_sens, "kinematic ceiling", 0.0, 0.0, runs,
               cell_seed(d_sens, seed), KINEMATIC)


def report(cells, sensing):
    labels = [label for label, _, _ in CONFIGURATIONS] + ["kinematic ceiling"]
    width = max(len(label) for label in labels)

    print("\ncollisions per cell, I-3DVO optimal plane, dynamic ownship\n")
    print(f"{'configuration':>{width}} " + "".join(f"{d:>8.0f} m" for d in sensing))
    for label in labels:
        row = f"{label:>{width}} "
        for d_sens in sensing:
            cell = next((c for c in cells
                         if c["configuration"] == label and c["d_sens"] == d_sens), None)
            row += f"{cell['collisions']:>10d}" if cell else f"{'--':>10}"
        print(row)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", type=int, default=200)
    parser.add_argument("--workers", type=int, default=1)
    parser.add_argument("--sensing", type=float, nargs="+", default=list(SENSING))
    parser.add_argument("--out", default="results/chapter2/lag_margin.json")
    args = parser.parse_args(argv)

    tau = velocity_time_constant()
    print(f"Chapter 2 cascade: velocity error reaches 1/e at t = {tau:.2f} s "
          f"(saturation 3 m/s, D15)")

    started = time.time()
    todo = list(jobs(args.runs, args.sensing))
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
        "cells": cells,
        "elapsed_s": round(time.time() - started, 1),
    }

    with open(args.out, "w") as sink:
        json.dump(results, sink, indent=2)
        sink.write("\n")

    report(cells, args.sensing)
    print(f"\n{args.out} ({results['elapsed_s']} s)")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
