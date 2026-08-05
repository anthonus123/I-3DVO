"""How much settling time can be bought by re-picking the TURN MAGNITUDE alone?

The user's proposal is to feed the precomputed `t_settle` table into Eq (2.32)
so the commanded escape is one the vehicle can actually reach. Eq (2.32) sets
the turn magnitude and nothing else -- the clock angle is the safe plane `phi`,
which contribution 1 fixes. So the question that decides the proposal is:

    holding `phi` at whatever the law chose, how much faster is the BEST turn
    magnitude than the one Eq (2.32) commands, and does it fit `t_budget`?

Reported against `t_budget = (d_sens - rpz)/|v_rel|`, exact for this population.
"""
import sys

import numpy as np

sys.path.insert(0, "/home/anthony/Documents/GitRepos/I-3DVO")

from i3dvo.velocity_obstacle import Params
from sim.experiment_anisotropy import response
from sim.scenario import sample_encounter
from sim.velocity_obstacle import METHOD_OPTIMAL, escape_velocity_ch2

V_OWN = np.array([1.0, 0.0, 0.0])
X_OWN0 = np.array([-10.0, 0.0, 0.0])
N = 60
CANDIDATES = np.arange(45.0, 91.0, 5.0)   # the range Eq (2.32) can reach

np.seterr(all="ignore")


def detection_state(scenario, d_sens, rpz=1.0):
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


def escape(turn_deg, clock_deg, speed):
    turn, clock = np.radians(turn_deg), np.radians(clock_deg)
    return speed * np.array([np.cos(turn),
                             np.sin(turn) * np.cos(clock),
                             np.sin(turn) * np.sin(clock)])


def settle(target):
    t = response(target)[1]
    return 10.0 if t is None else t


print(f"n = {N} per cell, turn candidates {CANDIDATES[0]:.0f}-{CANDIDATES[-1]:.0f} deg "
      f"at the plane the law chose")
print(f"{'d_sens':>7s} {'n':>4s} {'eps turn':>9s} {'t_settle(eps)':>14s}"
      f" {'best turn':>10s} {'t_settle(best)':>15s} {'t_budget':>9s}"
      f" {'late(eps)':>10s} {'late(best)':>11s}")

for d_sens in (10.0, 4.0, 3.0):
    rng = np.random.default_rng(20260727)
    params = Params(rpz=1.0, n_vertices=100, d_sens=d_sens)
    eps_turn, eps_t, best_turn, best_t, budgets = [], [], [], [], []
    late_eps = late_best = 0
    for _ in range(N):
        s = sample_encounter(rng)
        x_own, x_int, t_budget = detection_state(s, d_sens)
        sol = escape_velocity_ch2(x_own, V_OWN, x_int, s.v_int,
                                  params, METHOD_OPTIMAL)
        if not sol.engaged or sol.degenerate:
            continue
        if not np.all(np.isfinite(sol.v_target)):
            continue
        turn, clock = turn_and_clock(sol.v_target)
        speed = float(np.linalg.norm(sol.v_target))

        t_eps = settle(sol.v_target)
        times = [settle(escape(c, clock, speed)) for c in CANDIDATES]
        i = int(np.argmin(times))

        eps_turn.append(turn)
        eps_t.append(t_eps)
        best_turn.append(CANDIDATES[i])
        best_t.append(times[i])
        budgets.append(t_budget)
        late_eps += int(t_eps > t_budget)
        late_best += int(times[i] > t_budget)

    n = len(eps_t)
    print(f"{d_sens:>7.0f} {n:>4d} {np.median(eps_turn):>8.1f}"
          f" {np.median(eps_t):>13.2f} {np.median(best_turn):>9.1f}"
          f" {np.median(best_t):>14.2f} {np.median(budgets):>9.2f}"
          f" {late_eps / n:>9.0%} {late_best / n:>10.0%}")

    # The clock-dependence is the whole question: does overturning help or hurt?
    verticality = None
print("\n--- does overturning help or hurt, by plane verticality? "
      "(d_sens = 3 m) ---")
rng = np.random.default_rng(20260727)
params = Params(rpz=1.0, n_vertices=100, d_sens=3.0)
buckets = {"horizontal (<30)": [], "diagonal (30-60)": [], "vertical (>60)": []}
for _ in range(N):
    s = sample_encounter(rng)
    x_own, x_int, _ = detection_state(s, 3.0)
    sol = escape_velocity_ch2(x_own, V_OWN, x_int, s.v_int, params, METHOD_OPTIMAL)
    if not sol.engaged or sol.degenerate or not np.all(np.isfinite(sol.v_target)):
        continue
    turn, clock = turn_and_clock(sol.v_target)
    speed = float(np.linalg.norm(sol.v_target))
    vert = abs(((clock + 90) % 180) - 90)
    key = ("horizontal (<30)" if vert < 30
           else "diagonal (30-60)" if vert <= 60 else "vertical (>60)")
    # settling at 60 deg against 90 deg in the SAME plane: the sign of overturn
    buckets[key].append((settle(escape(60.0, clock, speed)),
                         settle(escape(90.0, clock, speed))))
print(f"{'plane':>18s} {'n':>4s} {'t(60 deg)':>10s} {'t(90 deg)':>10s} {'overturn':>10s}")
for key, rows in buckets.items():
    if not rows:
        print(f"{key:>18s} {0:>4d}   (none)")
        continue
    a = np.array(rows)
    delta = np.median(a[:, 1] - a[:, 0])
    print(f"{key:>18s} {len(rows):>4d} {np.median(a[:, 0]):>10.2f}"
          f" {np.median(a[:, 1]):>10.2f} {delta:>+9.2f}s")
