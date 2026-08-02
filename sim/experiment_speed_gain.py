"""When does the thesis's contribution 2 -- the speed increase -- actually fire?

    python3 -m sim.experiment_speed_gain            # both experiments, ~2 min
    python3 -m sim.experiment_speed_gain --runs 50  # a smoke test

Section 2.2.2 motivates Eq (2.30) as the SHORT-SENSING contribution: when the
sensing distance is small there is no pure turn out of the velocity obstacle, so
the ownship scales its speed by an integer gain `k` until the discriminant turns
positive. `CLAUDE.md` repeats that framing, and so does every write-up in this
repo. **The framing is incomplete, and the two experiments here measure how.**

`discriminant(m, px, py, s) = s^2 (m^2 + 1) - (m px - py)^2`, so `k` grows
exactly while

    |v_own|  <  distance from the origin of velocity space to the bounding line

and that distance is set by the intruder's velocity and the cone's half-angle,
not by `d_sens` on its own. `d_sens` enters only through `alpha_vo =
arcsin(rpz / d_oi)`, i.e. through the RATIO `rpz / d_oi` -- and it competes with
the speed ratio `|v_int| / |v_own|`.

- `boundary` maps that trade directly: the smallest speed ratio that fires the
  gain, against `rpz / d_oi`, for both implementations of the law.
- `chapter2` counts what happens in the thesis's own Monte Carlo: the conic and
  the gain at the FIRST engagement of every Table 2.2 encounter. The first
  engagement is the only one that matters for the two dynamic columns -- the
  1e-5 re-plan gate never re-opens inside the 15 s run (`CLAUDE.md`).

Neither experiment changes any shipped code path; both call the laws as they
stand.
"""

import argparse
import json
import platform
import sys
import time
from dataclasses import replace

import numpy as np

from i3dvo import Params, escape_velocity
from i3dvo.velocity_obstacle import cone, buffer_velocity
from sim.monte_carlo import SENSING_DISTANCES
from sim.scenario import sample_encounter
from sim.velocity_obstacle import (METHOD_OPTIMAL, METHOD_TWELVE,
                                   escape_velocity_ch2,
                                   is_collision_imminent_ch2)

# The buffer rate that reproduces the Gazebo runs and the archived scripts. The
# flight-log split (w = 1 for 13 of the Aug-17 runs) is a fact about the 2021
# campaign, not about this question; both values are reported by `boundary`.
BUFFER_RATE = 2.0

SEED = 20260727     # the seed `results/table_2_2.json` was generated under


def _staged(d_oi, azimuth_deg, elevation_deg, own_speed, intruder_speed):
    """Ownship at the origin heading north, intruder on a collision course.

    Elevation is signed as the law sees it: negative puts the intruder BELOW the
    ownship, which is the only side the fixture can fly, because D2 makes every
    escape a climb. Returns None when no constant-speed collision course exists
    (a slow intruder cannot catch a fast ownship from ahead).
    """
    p_own = np.zeros(3)
    v_own = np.array([own_speed, 0.0, 0.0])

    az, el = np.radians(azimuth_deg), np.radians(elevation_deg)
    direction = np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), -np.sin(el)])
    p_int = p_own + d_oi * direction

    toward = -direction
    b = float(v_own @ toward)
    under_root = b ** 2 - own_speed ** 2 + intruder_speed ** 2
    if under_root < 0.0:
        return None

    closing = -b + np.sqrt(under_root)
    if closing <= 0.0:
        return None

    return p_own, v_own, p_int, v_own + closing * toward, closing


def _gain_of(staged, params, chapter2):
    """The gain the named law commands on this geometry, or None if not engaged.

    A negative discriminant is the *signal* here -- it is what makes `k` grow --
    so numpy's invalid-value warnings are suppressed for the call rather than
    escalated as the test suite escalates them.
    """
    p_own, v_own, p_int, v_int, _ = staged

    with np.errstate(invalid="ignore", divide="ignore"):
        if chapter2:
            solution = escape_velocity_ch2(p_own, v_own, p_int, v_int, params,
                                           METHOD_OPTIMAL)
        else:
            solution = escape_velocity(p_own, v_own, p_int, v_int, params)

    if not solution.engaged:
        return None

    return {"conic": solution.conic, "gain": solution.gain,
            "turn_deg": float(np.degrees(abs(solution.turn_angle)))}


def boundary(fractions, ratios, buffer_rates=(1.0, 2.0), d_oi=10.0,
             own_speed=2.0, azimuth_deg=0.0, elevation_deg=-3.0):
    """Smallest speed ratio that fires the gain, against `rpz / d_oi`.

    Held fixed at one range and one speed with `rpz` scaled instead, because the
    law is very nearly scale-free: `alpha_vo` depends on `rpz / d_oi` alone and
    the turn geometry on `|v_int| / |v_own|` alone. The one thing that breaks
    the invariance is the buffer (D6), which adds a VELOCITY to `D_vo`, a
    length -- so the two rates are both reported rather than one being picked.
    """
    rows = []
    for buffer_rate in buffer_rates:
        for fraction in fractions:
            params = Params(rpz=fraction * d_oi, d_sens=d_oi + 1e-9,
                            buffer_rate=buffer_rate)
            row = {"rpz_over_d_oi": fraction, "buffer_rate": buffer_rate,
                   "alpha_vo_deg": float(np.degrees(np.arcsin(fraction))),
                   "min_ratio_flight": None, "min_ratio_chapter2": None}

            for ratio in ratios:
                staged = _staged(d_oi, azimuth_deg, elevation_deg, own_speed,
                                 ratio * own_speed)
                if staged is None:
                    continue

                for key, chapter2 in (("min_ratio_flight", False),
                                      ("min_ratio_chapter2", True)):
                    if row[key] is not None:
                        continue
                    answer = _gain_of(staged, params, chapter2)
                    if answer is not None and answer["gain"] > 1:
                        row[key] = float(ratio)

            rows.append(row)

    return rows


def first_engagement(scenario, params, method, t_step=0.005, t_final=15.0):
    """Walk the undisturbed encounter forward to the law's first engagement.

    Both ownship models fly the straight leg until something engages -- the
    kinematic one is snapped onto `v_target`, which is still `v_own`, and the
    dynamic one starts at trim -- so the first solve of a Monte Carlo run is
    reproduced exactly by propagating in a straight line. After it, the two
    dynamic columns never re-plan at all (the 1e-5 gate), so for them this is
    not merely the first engagement but the only one.
    """
    x_own = np.array(scenario.x_own, dtype=float)
    v_own = np.array(scenario.v_own, dtype=float)
    x_int = np.array(scenario.x_int, dtype=float)
    v_int = np.array(scenario.v_int, dtype=float)

    for step in range(1, int(round(t_final / t_step)) + 1):
        x_own = x_own + t_step * v_own
        x_int = x_int + t_step * v_int
        if float(np.linalg.norm(x_int - x_own)) < params.rpz:
            return None

        with np.errstate(invalid="ignore", divide="ignore"):
            c = cone(x_own, x_int, params)
            v_buffered, _, _ = buffer_velocity(c, v_int, params)
            if not is_collision_imminent_ch2(x_own, x_int, v_own, v_buffered,
                                             c.alpha_vo, c.d_oi, params.d_sens):
                continue

            solution = escape_velocity_ch2(x_own, v_own, x_int, v_int, params, method)

        if not solution.engaged:
            return None

        return {"t_s": step * t_step, "d_oi": float(c.d_oi),
                "conic": solution.conic, "gain": solution.gain,
                "speed_ratio": float(np.linalg.norm(v_int) / np.linalg.norm(v_own))}

    return None


def boundary_ratio(rows, fraction, buffer_rate=BUFFER_RATE):
    """The `boundary` threshold at one `rpz / d_oi`, linearly interpolated.

    Only a reference line: `boundary` is measured on one head-on geometry at one
    elevation, and the Table 2.2 encounters arrive on every bearing. It says
    where the gain SHOULD start firing, not where it must.
    """
    known = sorted((row["rpz_over_d_oi"], row["min_ratio_chapter2"]) for row in rows
                   if row["buffer_rate"] == buffer_rate
                   and row["min_ratio_chapter2"] is not None)
    if not known:
        return None

    xs = [x for x, _ in known]
    ys = [y for _, y in known]

    return float(np.interp(fraction, xs, ys))


def chapter2(n_runs, params, boundary_rows, sensing_distances=SENSING_DISTANCES,
             seed=SEED):
    """Conic and gain at first engagement, over the Table 2.2 encounters.

    Same seeds as `sim.monte_carlo.cell_jobs`, so these are the same encounters
    `results/table_2_2.json` was measured on -- cell by cell, not merely the
    same distribution.

    The encounter population fixes the speed ratio: the intruder must reach the
    origin in the same 10 s from `x_i in [10,13], y_i, z_i in [-8,8]`, so its
    speed is `|x_i| / 10` against the ownship's 1 m/s -- between 1.00 and 1.73.
    That range is the whole reason `ratio_firing_min` is worth recording next to
    the boundary: if the gain is a speed-ratio effect, the encounters that fire
    it must be the fast end of that interval and nothing else.
    """
    rows = []
    for i, d_sens in enumerate(sensing_distances):
        cell_params = replace(params, d_sens=d_sens)
        for name, method in (("I-3DVO (optimal plane)", METHOD_OPTIMAL),
                             ("3DVO (twelve planes)", METHOD_TWELVE)):
            rng = np.random.default_rng(seed + i)
            conics = {"ellipse": 0, "hyperbola": 0, "plane": 0}
            gains = {}
            never = 0
            firing = []
            quiet = []

            for _ in range(n_runs):
                answer = first_engagement(sample_encounter(rng), cell_params, method)
                if answer is None:
                    never += 1
                    continue
                conics[answer["conic"]] += 1
                gains[answer["gain"]] = gains.get(answer["gain"], 0) + 1
                (firing if answer["gain"] > 1 else quiet).append(answer["speed_ratio"])

            rows.append({"d_sens": d_sens, "method": name, "n": n_runs,
                         "never_engaged": never, "conics": conics,
                         "gains": {str(k): v for k, v in sorted(gains.items())},
                         "gain_runs": sum(v for k, v in gains.items() if k > 1),
                         "ratio_firing_min": min(firing) if firing else None,
                         "ratio_quiet_max": max(quiet) if quiet else None,
                         "boundary_ratio_at_d_sens":
                             boundary_ratio(boundary_rows, params.rpz / d_sens)})

    return rows


def report(results):
    print("\nBOUNDARY -- smallest |v_int|/|v_own| that fires the gain "
          "(head-on, elevation -3 deg)\n")
    print(f"{'rpz/d_oi':>9} {'alpha_vo':>9} {'w':>4} {'flight law':>12} {'Chapter 2':>12}")
    for row in results["boundary"]:
        def show(value):
            return "-- none --" if value is None else f"{value:.2f}"
        print(f"{row['rpz_over_d_oi']:>9.2f} {row['alpha_vo_deg']:>8.1f}d "
              f"{row['buffer_rate']:>4.0f} {show(row['min_ratio_flight']):>12} "
              f"{show(row['min_ratio_chapter2']):>12}")

    print("\nCHAPTER 2 -- conic and gain at the first (and, for the dynamic "
          "columns, only) engagement\n")
    print(f"{'d_sens':>7} {'method':>23} {'ellipse':>8} {'hyperb':>7} {'plane':>6} "
          f"{'never':>6} {'k>1':>5} {'fires>=':>8} {'quiet<=':>8} {'bound':>6}")
    for row in results["chapter2"]:
        def show(value):
            return "  --  " if value is None else f"{value:.2f}"
        print(f"{row['d_sens']:>7.0f} {row['method']:>23} "
              f"{row['conics']['ellipse']:>8} {row['conics']['hyperbola']:>7} "
              f"{row['conics']['plane']:>6} {row['never_engaged']:>6} "
              f"{row['gain_runs']:>5} {show(row['ratio_firing_min']):>8} "
              f"{show(row['ratio_quiet_max']):>8} "
              f"{show(row['boundary_ratio_at_d_sens']):>6}")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--runs", type=int, default=500,
                        help="encounters per cell for the chapter2 experiment")
    parser.add_argument("--out", default="results/chapter2/speed_gain.json")
    args = parser.parse_args(argv)

    started = time.time()
    params = Params(rpz=1.0, buffer_rate=BUFFER_RATE)

    results = {
        "generated": time.strftime("%Y-%m-%dT%H:%M:%S"),
        "machine": platform.node(),
        "python": platform.python_version(),
        "seed": SEED,
        "runs_per_cell": args.runs,
        "params": {"rpz": params.rpz, "buffer_rate": params.buffer_rate,
                   "n_vertices": params.n_vertices},
        "boundary": boundary(fractions=[round(0.05 * i, 2) for i in range(2, 19)],
                             ratios=[round(0.10 * i, 2) for i in range(2, 101)]),
    }
    results["chapter2"] = chapter2(args.runs, params, results["boundary"])
    results["elapsed_s"] = round(time.time() - started, 1)

    with open(args.out, "w") as sink:
        json.dump(results, sink, indent=2)
        sink.write("\n")

    report(results)
    print(f"\n{args.out} ({results['elapsed_s']} s)")

    return 0


if __name__ == "__main__":
    sys.exit(main())
