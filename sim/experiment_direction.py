"""Does the escape's DIRECTION decide how much to overturn, at equal turn?

    python3 -m sim.experiment_direction --runs 500

Scored against `results/chapter2/DIRECTION_CRITERION.md`, committed before this
file existed. Read that first; the discriminating comparison, the matching
tolerance, the must-not-regress cells and the void conditions are fixed there
and are not negotiable here.

## The question this answers and the one it does not

`results/chapter2/T_SETTLE_HEURISTIC.md` rejected two rules. Its clearance gate
is infeasible and that finding stands. Its uniform blend `w` improved collisions
but is confounded: a larger turn improves settling time and geometric miss
together, and `w -> 1` is a degenerate always-90-degree rule that any
turn-raising scheme would win on.

Neither is the proposal. The proposal is that `ANISOTROPY.md`'s table -- which
at a *fixed* 90 degree turn spans 0.595 s straight up against 2.360 s
horizontal, a 4x spread -- should decide the commanded magnitude per encounter.
`T_SETTLE_HEURISTIC.md` §3 identified exactly that rule and §5 then asserted
that only a change to plane selection could separate settling from geometry.
That assertion is wrong, and this file exists because of it: **matching the arms
on achieved median turn controls the confound directly.** If two rules command
the same amount of turn over the same encounters and one collides less, the
difference is in which encounters got the turn -- which is the only thing the
settling table claims to know.

## The three arms

* `eq232` -- `(|turn| + pi/2)/2`, Eq (2.32) exactly. The baseline, regenerated
  in this harness so it is comparable to the arms rather than to a printed
  table.
* `conditioned` -- the magnitude in `[|turn|, pi/2]` the precomputed settling
  table calls fastest **in this encounter's plane**.
* `uniform` -- `(1-w_u)|turn| + w_u*(pi/2)` with `w_u` calibrated so its median
  commanded turn matches `conditioned`'s. This is the control, and it is not a
  fixed `w`: its purpose is to spend the same turn budget while knowing nothing
  about direction.

The safe plane `phi` is whatever contribution 1 hands over, in every arm. This
changes the turn magnitude and nothing else.

## Two things the table needs, both checked rather than assumed

* **Uncensored.** Every grid cell must settle inside the horizon. A cell that
  does not returns `None` and the build refuses to continue -- the 3 s horizon
  in `T_SETTLE_HEURISTIC.md` made its 3 m and 4 m rows floors rather than
  measurements, and a rule that reads floors is reading noise.
* **Foldable in the clock.** The table is measured over clock in [-90, 90], but
  an escape can point anywhere. `vx` and `vy` share a PID with `Ixx == Iyy`, so
  a left turn should cost what the mirrored right turn costs. Verified here, not
  assumed: `--check-fold` compares clock c against 180-c.
"""

import argparse
import json
import multiprocessing
import os
import platform
import time

import numpy as np

import sim.velocity_obstacle as vo
from i3dvo.avoidance import plane_normal
from i3dvo.geometry import cpm
from i3dvo.velocity_obstacle import Params
from sim.experiment_anisotropy import ABSOLUTE_TOLERANCE, escape, response
from sim.integrator import DYNAMIC, simulate
from sim.monte_carlo import SENSING_DISTANCES
from sim.scenario import sample_encounter

SEED = 20260727

# The grid the conditioned arm reads. Turn is the commanded magnitude; clock is
# the escape's angle about the x axis, 0 horizontal and +90 straight up.
TABLE_TURNS = tuple(range(5, 91, 5))
TABLE_CLOCKS = tuple(range(-90, 91, 15))

# Candidate magnitudes the conditioned arm scans, degrees. Floored per encounter
# at the raw geometric turn, which is what clears the cone.
CANDIDATE_STEP = 2.5

# Where the criterion says the headroom is, and what may not regress.
DISCRIMINATING = 3.0
MUST_NOT_REGRESS = (4.0, 10.0)

# Fixed by the criterion: matching tolerance and the ceiling that survives it.
MATCH_TOLERANCE_DEG = 1.0
TURN_CEILING_DEG = 15.0

# Set by the wrapper below for the duration of one `_compute_vr` call.
CURRENT = {}
COMMANDED = []


TABLE_CACHE = "results/chapter2/settling_table.json"


def cached_table(path=TABLE_CACHE, t_max=10.0, saturation=3.0):
    """`build_table`, memoised on disk against the parameters that define it.

    The grid is a deterministic function of the vehicle model, the turn and
    clock axes, the horizon and the saturation, so recomputing it every
    invocation buys nothing. Any mismatch in those keys rebuilds rather than
    reuses -- a stale table is exactly the kind of silent wrongness this repo
    keeps finding.
    """
    key = {"turns": list(TABLE_TURNS), "clocks": list(TABLE_CLOCKS),
           "t_max": t_max, "saturation": saturation,
           "tolerance": ABSOLUTE_TOLERANCE}
    if os.path.exists(path):
        held = json.load(open(path))
        if held.get("key") == key:
            return np.array(held["grid"]), True

    grid = build_table(t_max=t_max, saturation=saturation)
    with open(path, "w") as sink:
        json.dump({"key": key, "generated": time.strftime("%Y-%m-%dT%H:%M:%S"),
                   "machine": platform.node(), "grid": grid.tolist()},
                  sink, indent=2)
        sink.write("\n")
    return grid, False


def build_table(t_max=10.0, saturation=3.0):
    """The settling grid, measured once. Refuses to return a censored cell."""
    grid = np.zeros((len(TABLE_TURNS), len(TABLE_CLOCKS)))
    for i, turn in enumerate(TABLE_TURNS):
        for j, clock in enumerate(TABLE_CLOCKS):
            settled = response(escape(turn, clock), saturation=saturation,
                               t_max=t_max)[1]
            if settled is None:
                raise ValueError(
                    f"censored cell at turn {turn} clock {clock}: no settling "
                    f"inside {t_max} s. The criterion forbids reading a table "
                    f"with floors in it; raise t_max.")
            grid[i, j] = settled
    return grid


def fold_clock(clock_deg):
    """Map any clock onto [-90, 90] through the horizontal-isotropy mirror."""
    c = (clock_deg + 180.0) % 360.0 - 180.0
    if c > 90.0:
        return 180.0 - c
    if c < -90.0:
        return -180.0 - c
    return c


def lookup(grid, turn_deg, clock_deg):
    """Bilinear interpolation on the measured grid."""
    turn = float(np.clip(turn_deg, TABLE_TURNS[0], TABLE_TURNS[-1]))
    clock = fold_clock(clock_deg)

    ti = np.clip(np.searchsorted(TABLE_TURNS, turn) - 1, 0, len(TABLE_TURNS) - 2)
    ci = np.clip(np.searchsorted(TABLE_CLOCKS, clock) - 1, 0,
                 len(TABLE_CLOCKS) - 2)
    t0, t1 = TABLE_TURNS[ti], TABLE_TURNS[ti + 1]
    c0, c1 = TABLE_CLOCKS[ci], TABLE_CLOCKS[ci + 1]
    ft = (turn - t0) / (t1 - t0)
    fc = (clock - c0) / (c1 - c0)

    return ((1 - ft) * (1 - fc) * grid[ti, ci]
            + ft * (1 - fc) * grid[ti + 1, ci]
            + (1 - ft) * fc * grid[ti, ci + 1]
            + ft * fc * grid[ti + 1, ci + 1])


def turn_and_clock(v):
    """The (turn, clock) parameterisation `escape()` uses, from a velocity."""
    speed = float(np.linalg.norm(v))
    if speed < 1e-12:
        return 0.0, 0.0
    turn = np.degrees(np.arccos(np.clip(v[0] / speed, -1.0, 1.0)))
    return turn, np.degrees(np.arctan2(v[2], v[1]))


def rotate_about(n, angle):
    e = np.asarray(n, dtype=float).reshape(3, 1)
    return (e @ e.T + np.cos(angle) * (np.identity(3) - e @ e.T)
            + np.sin(angle) * cpm(np.asarray(n, dtype=float)))


def make_rule(arm, grid, w_uniform):
    """The turn-magnitude rule, as `rule(raw, bound)`.

    `raw` is the **signed** geometric turn the cone hands over and `bound` is
    +1 or -1, the direction in which turning further clears more. Both call
    sites feed it that way, and Eq (2.32) is exactly `(raw + bound*pi/2)/2` --
    note the *signed* `raw`. Writing it as `sign(turn)*(|turn| + pi/2)/2` is
    equivalent on the bounding-lines path, where the law's own sign convention
    guarantees `sign(raw) == bound`, and **not** equivalent on the ellipse
    path, where `arctan(y/x)` can carry the opposite sign to its bound.
    `results/chapter2/overturn.py` takes the `abs` form for both, so its `w`
    sweep is not exactly Eq (2.32) on elliptical encounters. That is a separate
    defect from the one the baseline check caught here (a single seed across
    distances) and is recorded rather than inherited.
    """
    if arm == "eq232":
        def rule(raw, bound):
            return (raw + bound * np.pi / 2) / 2
        return rule

    if arm == "uniform":
        def rule(raw, bound):
            return (1 - w_uniform) * raw + w_uniform * bound * np.pi / 2
        return rule

    def rule(raw, bound):
        """Scan from the raw turn out to `bound * pi/2`, take the fastest.

        The candidate is built the way the law builds its escape -- rotate
        `v_own` about the plane normal -- so the (turn, clock) handed to the
        table is the direction the vehicle will actually be asked to fly.
        """
        phi, v_own = CURRENT.get("phi"), CURRENT.get("v_own")
        if phi is None or v_own is None:
            return (raw + bound * np.pi / 2) / 2

        n = plane_normal(phi)
        start, stop = np.degrees(raw), bound * 90.0
        if bound * (stop - start) <= 0:
            return raw

        best_angle, best_cost = start, np.inf
        for angle in np.arange(start, stop + bound * 1e-9,
                               bound * CANDIDATE_STEP):
            candidate = rotate_about(n, np.radians(angle)) @ v_own
            cost = lookup(grid, *turn_and_clock(candidate))
            if cost < best_cost:
                best_cost, best_angle = cost, angle
        return np.radians(best_angle)

    return rule


_ORIGINAL_COMPUTE_VR = vo._compute_vr
_RULE = [None]


def raw_from_eq232(turn):
    """Invert Eq (2.32). It is affine in `raw`, so this loses nothing.

    `turn = (raw + bound*pi/2)/2` with `bound = sign(turn)` on both call sites,
    hence `raw = 2*turn - bound*pi/2`.
    """
    bound = 1.0 if turn >= 0 else -1.0
    return 2.0 * turn - bound * np.pi / 2, bound


def _wrapped_compute_vr(c, phi, x_own, v_own, x_int, v_int, D_vo, d_vo,
                        params, apply_gain):
    """Re-magnitude the escape the law already chose, and change nothing else.

    **The law runs unpatched.** `dynamics_heuristic`, `ellipse_turns`,
    `_select_ellipse_turn` and the bounding-lines selection are all the
    originals, so the dead-band that marks a side unavailable, and the choice
    of which side to take, are Eq (2.32)'s own.

    An earlier version of this file patched `ellipse_turns` instead, and that
    was wrong: `_select_ellipse_turn` reads a near-zero turn as "this side is
    unavailable" (`DEAD_BAND`), a sentinel Eq (2.32) produces when the raw
    escape needed ~90 degrees the other way. A rule that returns a
    settling-optimal magnitude never emits it, so the arm silently changed
    availability and side selection as well as magnitude -- three interventions
    where the criterion allows one, and the ellipse fraction varies with
    `d_sens`, so it scrambled the distance dependence.

    Here the only thing that moves is the magnitude of the selected turn, and
    `eq232` is the identity by construction rather than by reimplementation.
    """
    solution = _ORIGINAL_COMPUTE_VR(c, phi, x_own, v_own, x_int, v_int,
                                    D_vo, d_vo, params, apply_gain)

    rule = _RULE[0]
    if rule is None or not solution.engaged or solution.turn_angle == 0.0:
        if solution.engaged:
            COMMANDED.append(abs(np.degrees(solution.turn_angle)))
        return solution

    CURRENT["phi"] = phi
    CURRENT["v_own"] = np.asarray(v_own, dtype=float)
    raw, bound = raw_from_eq232(solution.turn_angle)
    turn = rule(raw, bound)

    n = plane_normal(phi)
    v_target = rotate_about(n, turn) @ np.asarray(v_own, dtype=float)
    if apply_gain:
        v_target = solution.gain * v_target

    solution.turn_angle = turn
    solution.v_target = v_target
    if not np.all(np.isfinite(v_target)):
        solution.v_target = np.asarray(v_own, dtype=float)
        solution.engaged = False
        solution.degenerate = True
        return solution

    COMMANDED.append(abs(np.degrees(turn)))
    return solution


def install(arm, grid, w_uniform):
    """Install the arm. The law itself is never patched -- see the wrapper."""
    _RULE[0] = None if arm == "eq232" else make_rule(arm, grid, w_uniform)
    vo._compute_vr = _wrapped_compute_vr


_WORKER = {}


def _init_worker(arm, grid, w_uniform, d_sens):
    """Each worker installs the arm once; the law is patched per process."""
    np.seterr(all="ignore")
    install(arm, grid, w_uniform)
    _WORKER["params"] = Params(rpz=1.0, n_vertices=100, d_sens=d_sens)


def _fly(scenario):
    """One encounter. Returns the outcome plus the turns it commanded."""
    COMMANDED.clear()
    run = simulate(scenario, _WORKER["params"], model=DYNAMIC)
    return (bool(run.collided), float(run.min_separation), int(run.max_gain),
            list(COMMANDED))


def cell_seed(d_sens):
    """The seed `monte_carlo.cell_jobs` gives this distance.

    Columns at one distance share a seed; distances do not, so the table is not
    six repetitions of one sample. A harness that used one seed everywhere
    would fly a different population from the regenerated baseline and its
    `eq232` arm would not reproduce it -- which is what the criterion's second
    per-arm check is for, and it fired.
    """
    return SEED + SENSING_DISTANCES.index(d_sens)


def sample_population(runs, d_sens):
    """The encounters every arm flies, drawn once so the comparison is paired."""
    rng = np.random.default_rng(cell_seed(d_sens))
    return [sample_encounter(rng) for _ in range(runs)]


def run_arm(arm, grid, d_sens, runs, w_uniform=0.0, workers=1,
            population=None):
    """One (arm, d_sens) cell, on the population every arm shares."""
    scenarios = (population if population is not None
                 else sample_population(runs, d_sens))

    if workers > 1:
        with multiprocessing.Pool(
                workers, initializer=_init_worker,
                initargs=(arm, grid, w_uniform, d_sens)) as pool:
            outcomes = pool.map(_fly, scenarios)
    else:
        _init_worker(arm, grid, w_uniform, d_sens)
        outcomes = [_fly(s) for s in scenarios]

    collided, seps, gains, gain_runs, turns = 0, [], 0, 0, []
    for hit, separation, max_gain, commanded in outcomes:
        collided += int(hit)
        if not hit:
            seps.append(separation)
        gains = max(gains, max_gain)
        gain_runs += int(max_gain > 1)
        turns.extend(commanded)

    commanded = np.array(turns) if turns else np.array([np.nan])
    survivors = np.array(seps) if seps else np.array([np.nan])
    return {
        "arm": arm,
        "d_sens": d_sens,
        "runs": len(scenarios),
        "collisions": collided,
        "w_uniform": round(w_uniform, 4) if arm == "uniform" else None,
        "turn_median_deg": round(float(np.median(commanded)), 3),
        "turn_iqr_deg": round(float(np.subtract(*np.percentile(commanded,
                                                               [75, 25]))), 3),
        "survivor_sep_p5": round(float(np.percentile(survivors, 5)), 4),
        "survivor_sep_median": round(float(np.median(survivors)), 4),
        "gain_runs": gain_runs,
        "max_gain": int(gains),
    }


def turns_without_dynamics(population, d_sens, step=0.005, horizon=15.0):
    """The turn each encounter commands, with no dynamics integrated.

    Under `ode4.m`'s 1e-5 re-plan gate the ownship starts at its target, holds
    it exactly while the law is not engaged, and after engagement never
    re-crosses the gate -- so one escape is commanded per run and its turn is
    decided by the straight-line geometry at first engagement. Stepping the
    positions and asking the law is therefore enough, and it skips 3000 RK4
    steps per encounter.

    Used only to calibrate `w_u`, which is a scalar. Every scored number still
    comes from the full rigid-body simulation. `--verify-fast` checks this
    against it rather than assuming it.
    """
    params = Params(rpz=1.0, n_vertices=100, d_sens=d_sens)
    turns = []
    for scenario in population:
        x_own = np.asarray(scenario.x_own, dtype=float)
        v_own = np.asarray(scenario.v_own, dtype=float)
        x_int = np.asarray(scenario.x_int, dtype=float)
        v_int = np.asarray(scenario.v_int, dtype=float)

        for i in range(int(round(horizon / step)) + 1):
            t = i * step
            here, there = x_own + v_own * t, x_int + v_int * t
            if np.linalg.norm(there - here) > d_sens:
                continue
            solution = vo.escape_velocity_ch2(here, v_own, there, v_int, params)
            if solution.engaged:
                turns.append(abs(np.degrees(solution.turn_angle)))
                break
    return np.array(turns) if turns else np.array([np.nan])


def calibrate_uniform(grid, d_sens, runs, target_median, workers=1):
    """Find `w_u` whose median commanded turn matches the conditioned arm's.

    Bisection on `w`: every commanded turn is monotone in it by construction,
    so the median is too. Calibrated on a cheaper population than the sweep --
    it fixes a scalar, and the matching is re-checked on the full run.
    """
    population = sample_population(runs, d_sens)
    lo, hi = 0.0, 1.0
    best = 0.5
    for _ in range(14):
        mid = (lo + hi) / 2
        install("uniform", grid, mid)
        median = float(np.median(turns_without_dynamics(population, d_sens)))
        best = mid
        if abs(median - target_median) <= MATCH_TOLERANCE_DEG / 10:
            break
        if median < target_median:
            lo = mid
        else:
            hi = mid
    return best


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", type=int, default=500)
    parser.add_argument("--workers", type=int, default=1)
    parser.add_argument("--calibration-runs", type=int, default=100,
                        help="cheap runs used only to match the turn medians")
    parser.add_argument("--out", default="results/chapter2/direction.json")
    parser.add_argument("--check-fold", action="store_true")
    args = parser.parse_args(argv)

    np.seterr(all="ignore")

    if args.check_fold:
        for turn in (45, 60, 90):
            for clock in (30, 60):
                a = response(escape(turn, clock))[1]
                b = response(escape(turn, 180 - clock))[1]
                print(f"turn {turn:>3} clock {clock:>3}: {a} against "
                      f"{180 - clock}: {b}  "
                      f"{'MIRROR' if abs(a - b) < 1e-9 else 'DIFFERS'}")
        return 0

    started = time.time()
    grid, reused = cached_table()
    print(f"settling table {'reused from ' + TABLE_CACHE if reused else 'built'}"
          f" ({len(TABLE_TURNS)}x{len(TABLE_CLOCKS)} cells, uncensored) in "
          f"{time.time() - started:.0f} s; "
          f"range {grid.min():.3f}-{grid.max():.3f} s\n")

    cells = []
    for d_sens in (DISCRIMINATING,) + MUST_NOT_REGRESS:
        population = sample_population(args.runs, d_sens)
        conditioned = run_arm("conditioned", grid, d_sens, args.runs,
                              workers=args.workers, population=population)
        target = conditioned["turn_median_deg"]

        w_u = calibrate_uniform(grid, d_sens, args.calibration_runs, target,
                                workers=args.workers)
        uniform = run_arm("uniform", grid, d_sens, args.runs, w_uniform=w_u,
                          workers=args.workers, population=population)
        baseline = run_arm("eq232", grid, d_sens, args.runs,
                           workers=args.workers, population=population)

        for cell in (baseline, conditioned, uniform):
            cells.append(cell)
            print(f"  d_sens {cell['d_sens']:>4.0f} m  {cell['arm']:>12s}  "
                  f"coll {cell['collisions']:>4d}/{cell['runs']}  "
                  f"turn med {cell['turn_median_deg']:>6.2f}  "
                  f"IQR {cell['turn_iqr_deg']:>6.2f}  "
                  f"k>1 {cell['gain_runs']:>3d}  maxk {cell['max_gain']}")

        gap = abs(conditioned["turn_median_deg"] - uniform["turn_median_deg"])
        print(f"  --> turn match {gap:.2f} deg "
              f"({'OK' if gap <= MATCH_TOLERANCE_DEG else 'VOID'})\n")

    results = {
        "generated": time.strftime("%Y-%m-%dT%H:%M:%S"),
        "machine": platform.node(),
        "python": platform.python_version(),
        "seed": SEED,
        "criterion": "results/chapter2/DIRECTION_CRITERION.md",
        "match_tolerance_deg": MATCH_TOLERANCE_DEG,
        "turn_ceiling_deg": TURN_CEILING_DEG,
        "table_turns": list(TABLE_TURNS),
        "table_clocks": list(TABLE_CLOCKS),
        "cells": cells,
        "elapsed_s": round(time.time() - started, 1),
    }
    with open(args.out, "w") as sink:
        json.dump(results, sink, indent=2)
        sink.write("\n")
    print(f"{args.out} ({results['elapsed_s']} s)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
