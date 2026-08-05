"""Does projecting the encounter forward by `t_settle` give the right overturn?

    python3 -m sim.experiment_projected --runs 200

**Exploratory. No criterion was fixed in advance, so nothing here is scored.**
It is a first look at the owner's rule, to decide whether it earns a
pre-registration.

Arms: `eq232` (the law unmodified), `projected_floor` (the method),
`projected` (kept only because its failure located a defect -- see
`HISTORICAL_TRIALS.md` section 5), and `always90`, the single control that
matters. The blind `w` blend was measured and then removed on 2026-08-05: it is
dominated by `always90` on collisions and by the projection on turn, so it
constrains nothing that `always90` does not.

## The rule

Eq (2.32) overturns by a fixed blend, `(|turn| + pi/2)/2`, in which the
vehicle's actual response appears nowhere. The proposal replaces that constant
with a forward projection, and the dynamics enter through the *geometry* rather
than through a correction term:

    the cone says 40 deg -- but you will not BE at 40 deg for t_settle seconds,
    so ask what the cone demands at the configuration you will be in by then

Concretely, holding the safe plane `phi` that contribution 1 chose:

    raw <- the geometric turn at the current configuration
    repeat:
        t_s   <- t_settle(raw, phi)                 # measured, precomputed
        x_own <- x_own + v_own * t_s                # neither has turned yet
        x_int <- x_int + v_int * t_s
        raw   <- max(raw, the geometric turn at THAT configuration)

`d_oi` shrinks under the projection, so `alpha_vo` widens and the re-solve hands
back a larger turn directly. There is no scan over candidate angles: the only
loop is the fixed point between `raw` and `t_settle(raw)`, and it is monotone by
construction and capped at four passes.

## What it is not

* **Not the `conditioned` arm of `DIRECTION.md`.** That *minimised* `t_settle`,
  which drives the turn toward the geometric minimum and spends the achieved-
  miss margin -- 66/500 at `d_sens = 4 m` against 0/500. Here `t_settle` is a
  constraint that only ever pushes the turn *up*.
* **Not direction B's `mu = tau*||dv||`.** That inflated `rpz`, which widens
  `alpha_vo`, pushes the conic hyperbolic and recruits Eq (2.30) -- the measured
  mechanism by which it died (`LAG_MARGIN.md`). This never touches `rpz`; it
  moves the positions the cone is built from.
* **Not a search.** See above.

## Three things fixed here rather than discovered later

* **Eq (2.32) is REPLACED, not stacked on.** The law runs unpatched and the arm
  inverts the heuristic off the turn it selected (`raw = 2*turn -
  sign(turn)*pi/2`, exact to 1e-15, `DIRECTION.md`), so the projection supplies
  the whole overturn. Stacking would confound the two.
* **Only the magnitude moves.** `phi` is the base solve's, so contribution 1 is
  untouched and this is one intervention rather than three -- the plane from an
  advanced solve would also change which side the law takes and whether it reads
  a side as unavailable (`_select_ellipse_turn`'s dead band).
* **The projection can run out of room.** If the advanced configuration is
  already inside `rpz`, no turn commanded now can be flown in time; the arm
  saturates at `pi/2` and records it. That fraction is reported, because a rule
  that saturates everywhere is `always90` wearing a projection.
"""

import argparse
import json
import multiprocessing
import platform
import time

import numpy as np

import sim.integrator as integrator
import sim.velocity_obstacle as vo
from i3dvo.avoidance import Solution, plane_normal
from i3dvo.velocity_obstacle import Params
from sim.experiment_direction import (TABLE_TURNS, cached_table, lookup,
                                      raw_from_eq232, rotate_about)
from sim.integrator import DYNAMIC, simulate
from sim.monte_carlo import SENSING_DISTANCES
from sim.scenario import sample_encounter
from sim.velocity_obstacle import METHOD_OPTIMAL

SEED = 20260727

MAX_ITER = 4
CONVERGED_RAD = np.radians(0.5)

CELLS = (10.0, 6.0, 4.0, 3.0)

# Per-run diagnostics the wrapper appends to, cleared before each encounter.
COMMANDED = []
ITERATIONS = []
SATURATED = []


def settle_seconds(grid, raw, phi):
    """`t_settle` for a turn of magnitude `|raw|` taken in plane `phi`.

    The law rotates `v_own` about `plane_normal(phi) = [0, -sin phi, cos phi]`,
    which carries `[1,0,0]` to `[cos t, sin t cos phi, sin t sin phi]` -- the
    same parameterisation `experiment_anisotropy.escape` uses, so the clock
    angle *is* `phi`. A negative turn is the mirrored escape, i.e. clock + 180,
    and `lookup` folds that back through the horizontal-isotropy mirror.
    """
    turn_deg = abs(np.degrees(raw))
    clock_deg = np.degrees(phi) + (180.0 if raw < 0 else 0.0)
    return float(lookup(grid, np.clip(turn_deg, TABLE_TURNS[0], TABLE_TURNS[-1]),
                        clock_deg))


def projected_turn(x_own, v_own, x_int, v_int, params, grid, base, method,
                   seed_at_eq232=False):
    """The fixed point between the commanded turn and its own settling time.

    Returns `(turn, iterations, saturated)`. Monotone in magnitude: the
    projection can only ask for more turn, never less, so a plane whose advanced
    solve happens to be cheaper cannot walk the answer back down.
    """
    if seed_at_eq232:
        # Seed the fixed point at the turn the law actually commands, not at the
        # inverted raw. The inversion is exact, but on the ellipse path a
        # near-zero raw is `_select_ellipse_turn`'s "side unavailable" sentinel,
        # and `t_settle(sentinel) ~ 0` makes the projection conclude there is
        # time to spare on precisely the encounters that have none. Measured at
        # `d_sens = 3 m`: the 7.5 % of runs the raw-seeded arm leaves
        # unsaturated hold 11 of its 11 collisions, a 73 % rate against 13.5 %
        # for the cell as a whole.
        bound = 1.0 if base.turn_angle >= 0 else -1.0
        magnitude = abs(base.turn_angle)
    else:
        raw, bound = raw_from_eq232(base.turn_angle)
        magnitude = abs(raw)
    phi = base.phi

    x_own = np.asarray(x_own, dtype=float)
    v_own = np.asarray(v_own, dtype=float)
    x_int = np.asarray(x_int, dtype=float)
    v_int = np.asarray(v_int, dtype=float)

    # Time of closest approach on the two current straight-line courses. The
    # projection must never step past it: separation *grows* again after it, so
    # an advanced configuration taken from beyond it looks safe when what
    # actually happened is that the encounter was decided while the ownship was
    # still turning. Found by smoke test -- it made a 3 m encounter that
    # saturates report no overturn at all.
    dx, dv = x_int - x_own, v_int - v_own
    closing = float(dv @ dv)
    t_cpa = max(0.0, -float(dx @ dv) / closing) if closing > 1e-12 else np.inf

    for iteration in range(1, MAX_ITER + 1):
        t_s = settle_seconds(grid, bound * magnitude, phi)

        if t_s >= t_cpa:
            # The encounter is over before the commanded velocity is reached.
            return bound * np.pi / 2, iteration, True

        x_own_a = x_own + v_own * t_s
        x_int_a = x_int + v_int * t_s

        if np.linalg.norm(x_int_a - x_own_a) <= params.rpz:
            # Nothing commanded now is flown before the protected zone is
            # breached. Turn as hard as the law allows and record it.
            return bound * np.pi / 2, iteration, True

        advanced = vo.escape_velocity_ch2(x_own_a, v_own, x_int_a, v_int,
                                          params, method)
        if not advanced.engaged or advanced.turn_angle == 0.0:
            return bound * magnitude, iteration, False

        raw_a, _ = raw_from_eq232(advanced.turn_angle)
        grown = max(magnitude, abs(raw_a))
        converged = grown - magnitude <= CONVERGED_RAD
        magnitude = grown
        if magnitude >= np.pi / 2:
            return bound * np.pi / 2, iteration, True
        if converged:
            return bound * magnitude, iteration, False

    return bound * magnitude, MAX_ITER, False


_GRID = [None]
_ARM = ["eq232"]


def _projected_law(x_own, v_own, x_int, v_int, params, method, tau=0.0,
                   fixed_margin=0.0):
    """Drop-in for `escape_velocity_lag_aware`, patched into the integrator.

    The law itself is never patched, so `_select_ellipse_turn`'s dead band, the
    side selection and the conic classification are all the originals. Only the
    magnitude of the turn the law already selected is rewritten.
    """
    base = vo.escape_velocity_ch2(x_own, v_own, x_int, v_int, params, method)

    if _ARM[0] == "eq232" or not base.engaged or base.turn_angle == 0.0:
        if base.engaged:
            COMMANDED.append(abs(np.degrees(base.turn_angle)))
        return base

    if _ARM[0] in ("projected", "projected_floor"):
        turn, iterations, saturated = projected_turn(
            x_own, v_own, x_int, v_int, params, _GRID[0], base, method,
            seed_at_eq232=(_ARM[0] == "projected_floor"))
        if _ARM[0] == "projected_floor" and abs(turn) < abs(base.turn_angle):
            # The projection may only ADD turn, never remove it.
            #
            # Stripping Eq (2.32) off is unsafe in one specific place: on the
            # ellipse path a near-zero raw turn is `_select_ellipse_turn`'s
            # *sentinel* for "this side is unavailable" (DEAD_BAND), not a
            # geometric escape. Inverting the heuristic hands that sentinel back
            # as a ~4 degree command. Measured: at `d_sens = 4 m` every one of
            # the unfloored arm's 9 collisions is such a run, median turn 4.3
            # degrees, while its 189 saturated runs collide 0 times.
            turn = base.turn_angle
    else:
        # `always90`, the one control that matters: it is where the projection
        # ends up whenever it saturates, so it decides whether the projection
        # adds anything at the short cells, and it bounds the turn cost from
        # above. The blind `w` blend was also measured and is removed -- see
        # `results/chapter2/HISTORICAL_TRIALS.md` section 4.
        bound = 1.0 if base.turn_angle >= 0 else -1.0
        turn, iterations, saturated = bound * np.pi / 2, 0, False

    v_target = rotate_about(plane_normal(base.phi), turn) @ np.asarray(v_own,
                                                                      dtype=float)
    v_target = base.gain * v_target
    if not np.all(np.isfinite(v_target)):
        return Solution(v_target=np.asarray(v_own, dtype=float), engaged=False,
                        degenerate=True)

    COMMANDED.append(abs(np.degrees(turn)))
    ITERATIONS.append(iterations)
    SATURATED.append(int(saturated))

    base.turn_angle = turn
    base.v_target = v_target
    return base


_WORKER = {}


def _init_worker(arm, grid, d_sens):
    np.seterr(all="ignore")
    _ARM[0], _GRID[0] = arm, grid
    integrator.escape_velocity_lag_aware = _projected_law
    _WORKER["params"] = Params(rpz=1.0, n_vertices=100, d_sens=d_sens)


def _fly(scenario):
    COMMANDED.clear()
    ITERATIONS.clear()
    SATURATED.clear()
    run = simulate(scenario, _WORKER["params"], model=DYNAMIC,
                   method=METHOD_OPTIMAL)
    return (bool(run.collided), float(run.min_separation), int(run.max_gain),
            list(COMMANDED), list(ITERATIONS), list(SATURATED))


def cell_seed(d_sens):
    """The seed `monte_carlo.cell_jobs` gives this distance -- not a single seed
    everywhere, which is the defect that voided a `DIRECTION.md` run."""
    return SEED + SENSING_DISTANCES.index(d_sens)


def sample_population(runs, d_sens):
    rng = np.random.default_rng(cell_seed(d_sens))
    return [sample_encounter(rng) for _ in range(runs)]


def run_arm(arm, grid, d_sens, runs, workers=1):
    scenarios = sample_population(runs, d_sens)

    if workers > 1:
        with multiprocessing.Pool(workers, initializer=_init_worker,
                                  initargs=(arm, grid, d_sens)) as pool:
            outcomes = pool.map(_fly, scenarios)
    else:
        _init_worker(arm, grid, d_sens)
        outcomes = [_fly(s) for s in scenarios]

    collided, seps, max_gain, gain_runs = 0, [], 1, 0
    turns, iters, sats, per_run = [], [], [], []
    for hit, separation, gain, commanded, iterations, saturated in outcomes:
        collided += int(hit)
        per_run.append(int(hit))
        if not hit:
            seps.append(separation)
        max_gain = max(max_gain, gain)
        gain_runs += int(gain > 1)
        turns.extend(commanded)
        iters.extend(iterations)
        sats.extend(saturated)

    commanded = np.array(turns) if turns else np.array([np.nan])
    survivors = np.array(seps) if seps else np.array([np.nan])
    return {
        "arm": arm,
        "d_sens": d_sens,
        "runs": len(scenarios),
        "collisions": collided,
        "turn_median_deg": round(float(np.median(commanded)), 3),
        "turn_iqr_deg": round(float(np.subtract(*np.percentile(commanded,
                                                              [75, 25]))), 3),
        "survivor_sep_p5": round(float(np.percentile(survivors, 5)), 4),
        "survivor_sep_median": round(float(np.median(survivors)), 4),
        "saturated_frac": (round(float(np.mean(sats)), 4) if sats else None),
        "iterations_median": (float(np.median(iters)) if iters else None),
        "gain_runs": gain_runs,
        "max_gain": max_gain,
        "collided_per_run": per_run,
    }


def mcnemar(a, b):
    """Exact one-sided McNemar on paired outcomes: does `b` collide less?"""
    discordant_a = sum(1 for x, y in zip(a, b) if x and not y)
    discordant_b = sum(1 for x, y in zip(a, b) if y and not x)
    n = discordant_a + discordant_b
    if n == 0:
        return discordant_a, discordant_b, 1.0
    from math import comb
    p = sum(comb(n, i) for i in range(discordant_b + 1)) / 2 ** n
    return discordant_a, discordant_b, min(1.0, p)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", type=int, default=200)
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--out", default="results/chapter2/projected.json")
    args = parser.parse_args()

    started = time.time()
    grid, cached = cached_table()
    print(f"settling table {'reused' if cached else 'built'}: "
          f"{grid.shape[0]}x{grid.shape[1]}, "
          f"{grid.min():.3f}-{grid.max():.3f} s")

    rows = []
    for d_sens in CELLS:
        by_arm = {}
        for arm in ("eq232", "projected", "projected_floor", "always90"):
            row = run_arm(arm, grid, d_sens, args.runs, workers=args.workers)
            by_arm[arm] = row
            rows.append(row)
            print(f"  {d_sens:5.1f} m  {arm:10s} "
                  f"{row['collisions']:4d}/{row['runs']}  "
                  f"turn {row['turn_median_deg']:6.2f} "
                  f"(IQR {row['turn_iqr_deg']:5.2f})  "
                  f"p5 {row['survivor_sep_p5']:6.3f}  "
                  f"sat {row['saturated_frac']}  "
                  f"iters {row['iterations_median']}")
        for arm in ("projected", "projected_floor", "always90"):
            b_a, b_b, p = mcnemar(by_arm["eq232"]["collided_per_run"],
                                  by_arm[arm]["collided_per_run"])
            print(f"  {d_sens:5.1f} m  McNemar eq232 vs {arm:9s}: "
                  f"eq232-only {b_a:3d}, {arm}-only {b_b:3d}, p = {p:.4g}")

    payload = {
        "generated": time.strftime("%Y-%m-%dT%H:%M:%S"),
        "machine": platform.node(),
        "seed": SEED,
        "runs": args.runs,
        "max_iter": MAX_ITER,
        "elapsed_s": round(time.time() - started, 1),
        "rows": rows,
    }
    with open(args.out, "w") as sink:
        json.dump(payload, sink, indent=2)
        sink.write("\n")
    print(f"wrote {args.out} in {payload['elapsed_s']} s")


if __name__ == "__main__":
    main()
