"""`overturn.py` re-run with the two things the first pass could not distinguish.

1. **Did removing Eq (2.32) recruit contribution 2?** `_turns_from_bounding_lines_ch2`
   loops `while ... or abs(turn) > pi/2`, and Eq (2.32) compresses every turn to
   <= pi/2, so that clause is inert at `w = 0.5` and live at `w = 0` -- where it
   would increment `k` and fire Eq (2.30)'s speed increase. If it fires, the
   `w = 0` arm is not "Eq (2.32) removed" but "removed AND sped up", and the
   collapse establishes nothing about Eq (2.32). `SPEED_GAIN.md`'s reference is
   0 firings in 2000 runs at `d_sens >= 3 m`.

2. **`min_separation` is censored.** `simulate` returns the step the separation
   first goes below `rpz`, so every collided run reports ~0.99 by construction.
   Reported over survivors only, where it means what it says.
"""
import os
import sys

import numpy as np

sys.path.insert(0, "/home/anthony/Documents/GitRepos/I-3DVO")

import sim.velocity_obstacle as vo
from i3dvo.velocity_obstacle import Params
from sim.integrator import DYNAMIC, simulate
from sim.scenario import sample_encounter

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from overturn import make_ellipse_turns, make_heuristic

N = 60
np.seterr(all="ignore")

print(f"n = {N} per cell, dynamic ownship, optimal plane, 1e-5 re-plan gate, "
      f"saturation 3 m/s (D15)")
print("min sep is over SURVIVORS only -- collided runs are censored at rpz")
print(f"\n{'d_sens':>7s} {'w':>6s} {'collisions':>11s} {'gain k>1':>9s}"
      f" {'max k':>6s} {'surv min sep p5':>16s} {'surv median':>12s}")

for d_sens in (4.0, 3.0):
    for w in (0.0, 0.5, 0.75):
        vo.dynamics_heuristic = make_heuristic(w)
        vo.ellipse_turns = make_ellipse_turns(w)

        rng = np.random.default_rng(20260727)
        params = Params(rpz=1.0, n_vertices=100, d_sens=d_sens)
        collided, gain_runs, max_k, survivors = 0, 0, 1, []
        for _ in range(N):
            scenario = sample_encounter(rng)
            run = simulate(scenario, params, model=DYNAMIC)
            collided += int(run.collided)
            gain_runs += int(run.max_gain > 1)
            max_k = max(max_k, run.max_gain)
            if not run.collided:
                survivors.append(run.min_separation)
        s = np.array(survivors)
        p5 = f"{np.percentile(s, 5):.3f}" if len(s) else "n/a"
        med = f"{np.median(s):.3f}" if len(s) else "n/a"
        print(f"{d_sens:>7.0f} {w:>6.2f} {collided:>7d}/{N:<3d} {gain_runs:>6d}/{N:<2d}"
              f" {max_k:>6d} {p5:>16s} {med:>12s}")
