"""Where do the law's escapes actually LAND in the (turn, clock) cost table?

The anisotropy of `results/chapter2/ANISOTROPY.md` is concentrated at small
turns and near-vertical clocks. This asks whether the escapes the law commands
ever reach that corner, and what verticality they get for free.

verticality 0 = a horizontal escape (the slow axis), 90 = straight up or down.
"""
import sys

import numpy as np

sys.path.insert(0, "/home/anthony/Documents/GitRepos/I-3DVO")

from i3dvo.velocity_obstacle import Params
from sim.scenario import sample_encounter
from sim.velocity_obstacle import METHOD_OPTIMAL, escape_velocity_ch2

V_OWN = np.array([1.0, 0.0, 0.0])
X_OWN0 = np.array([-10.0, 0.0, 0.0])

np.seterr(all="ignore")


def detection_state(scenario, d_sens, rpz=1.0):
    """`budget_proxy.detection_state`, inlined so importing it runs nothing."""
    d0 = scenario.x_int - X_OWN0
    v_rel = scenario.v_int - V_OWN
    separation = d_sens * (1.0 - 1e-9)
    t_det = 10.0 * (1.0 - separation / np.linalg.norm(d0))
    return (X_OWN0 + V_OWN * t_det,
            scenario.x_int + scenario.v_int * t_det,
            (d_sens - rpz) / np.linalg.norm(v_rel))


def turn_and_clock(v):
    v = np.asarray(v, dtype=float)
    n = np.linalg.norm(v)
    return (np.degrees(np.arccos(np.clip(v[0] / n, -1, 1))),
            np.degrees(np.arctan2(v[2], v[1])))


print(f"{'d_sens':>7s} {'n':>4s} {'turn p10/med/p90':>23s}"
      f" {'verticality p10/med/p90':>25s} {'turn<45':>8s} {'vert>60':>8s}")
for d_sens in (10.0, 6.0, 4.0, 3.0, 2.0):
    rng = np.random.default_rng(20260727)
    params = Params(rpz=1.0, n_vertices=100, d_sens=d_sens)
    turns, verts = [], []
    for _ in range(120):
        s = sample_encounter(rng)
        x_own, x_int, _ = detection_state(s, d_sens)
        sol = escape_velocity_ch2(x_own, V_OWN, x_int, s.v_int,
                                  params, METHOD_OPTIMAL)
        if not sol.engaged or sol.degenerate:
            continue
        if not np.all(np.isfinite(sol.v_target)):
            continue
        turn, clock = turn_and_clock(sol.v_target)
        turns.append(turn)
        verts.append(abs(((clock + 90) % 180) - 90))
    turns, verts = np.array(turns), np.array(verts)
    if not len(turns):
        print(f"{d_sens:>7.0f} {0:>4d}   (never engaged)")
        continue
    tq = np.percentile(turns, [10, 50, 90])
    cq = np.percentile(verts, [10, 50, 90])
    print(f"{d_sens:>7.0f} {len(turns):>4d}"
          f" {tq[0]:>7.1f} {tq[1]:>7.1f} {tq[2]:>7.1f}"
          f" {cq[0]:>10.1f} {cq[1]:>7.1f} {cq[2]:>7.1f}"
          f" {np.mean(turns < 45):>8.0%} {np.mean(verts > 60):>8.0%}")
