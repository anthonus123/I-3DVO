"""Does the ownship have TIME to reach the escape the law hands it?

For Section 2.4's population both vehicles reach the origin at t = 10 s, so the
relative position shrinks linearly and the time left at detection is exactly
    t_cpa = d_sens / |v_rel|,   |v_rel| = |x_int - x_own| / 10.

Compare that against the measured settling time of the escape actually
commanded, flown as a real step response from [1,0,0] m/s.
"""

import sys

import numpy as np

sys.path.insert(0, "/home/anthony/Documents/GitRepos/I-3DVO")

from i3dvo.velocity_obstacle import Params
from sim.experiment_anisotropy import response
from sim.scenario import sample_encounter
from sim.velocity_obstacle import METHOD_OPTIMAL, METHOD_TWELVE, escape_velocity_ch2

V_OWN = np.array([1.0, 0.0, 0.0])
X_OWN0 = np.array([-10.0, 0.0, 0.0])


def detection_state(scenario, d_sens, rpz=1.0):
    """Positions just inside the instant the separation first reaches `d_sens`.

    Just *inside*: the imminence gate tests `d_oi < d_sens` strictly, so placing
    the ownship exactly on the boundary makes engagement a coin flip on
    floating-point rounding -- which silently selected 27/120 of the encounters
    at 10 m and a different subset at every other row.

    The deadline is the separation reaching `rpz`, not zero.
    """
    d0 = scenario.x_int - X_OWN0
    v_rel = scenario.v_int - V_OWN
    separation = d_sens * (1.0 - 1e-9)
    t_det = 10.0 * (1.0 - separation / np.linalg.norm(d0))
    x_own = X_OWN0 + V_OWN * t_det
    x_int = scenario.x_int + scenario.v_int * t_det
    return x_own, x_int, (d_sens - rpz) / np.linalg.norm(v_rel)


def turn_and_clock(v_target):
    """Turn from straight ahead, and clock angle about x, in degrees."""
    v = np.asarray(v_target, dtype=float)
    n = np.linalg.norm(v)
    turn = np.degrees(np.arccos(np.clip(v[0] / n, -1, 1)))
    clock = np.degrees(np.arctan2(v[2], v[1]))
    return turn, clock


for method, label in ((METHOD_OPTIMAL, "I-3DVO (optimal plane)"),
                      (METHOD_TWELVE, "3DVO baseline (twelve planes)")):
    print(f"\n=== {label} ===")
    print(f"{'d_sens':>7s} {'n':>4s} {'turn deg':>17s} {'t_settle s':>17s}"
          f" {'t_cpa s':>15s} {'too slow':>9s}")
    for d_sens in (10.0, 6.0, 4.0, 3.0, 2.0):
        rng = np.random.default_rng(20260727)
        params = Params(rpz=1.0, n_vertices=100, d_sens=d_sens)
        turns, settles, cpas, late, engaged = [], [], [], 0, 0
        for _ in range(120):
            scenario = sample_encounter(rng)
            x_own, x_int, t_cpa = detection_state(scenario, d_sens)
            sol = escape_velocity_ch2(x_own, V_OWN, x_int, scenario.v_int,
                                      params, method)
            if not sol.engaged or sol.degenerate:
                continue
            if not np.all(np.isfinite(sol.v_target)):
                continue
            engaged += 1
            turn, _ = turn_and_clock(sol.v_target)
            t_settle = response(sol.v_target)[1]
            if t_settle is None:
                t_settle = 10.0
            turns.append(turn)
            settles.append(t_settle)
            cpas.append(t_cpa)
            late += int(t_settle > t_cpa)
        if not engaged:
            print(f"{d_sens:>7.0f} {0:>4d}   (never engaged)")
            continue
        print(f"{d_sens:>7.0f} {engaged:>4d}"
              f" {np.median(turns):>7.1f} [{np.min(turns):>4.0f},{np.max(turns):>4.0f}]"
              f" {np.median(settles):>7.2f} [{np.min(settles):>4.2f},{np.max(settles):>4.2f}]"
              f" {np.median(cpas):>6.2f} [{np.min(cpas):>4.2f},{np.max(cpas):>4.2f}]"
              f" {late / engaged:>8.0%}")
