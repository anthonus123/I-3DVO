"""Is the exact-in-azimuth solver better than the lattice, and is it faster?

    python3 -m multi.experiment_exact --samples 200

The two kill conditions `paper/DIRECTIONS.md` §1 fixed for direction A, and
this module is written so both can fire.

**1. Optimality.** `multi.exact.select_exact` must never be beaten by a lattice
sixteen times denser than the shipped one by more than that lattice's own
resolution. If a 65536-point lattice ever finds a materially smaller turn, the
boundary characterisation is wrong and the direction is dead on its merits.

**2. Speed.** It must beat the 4096-point lattice it would replace. `DIRECTIONS`
is explicit that this is the condition at risk -- the prototype ran 10 to 100
times *slower* -- and that if it fails, only an accuracy claim survives, which
`experiment_plane_family_dynamic` already showed is invisible in closed loop.
The number is reported here whichever way it comes out.

The finer lattice is installed by rebinding `policy._LATTICE` for the duration
of the measurement. That is deliberate rather than a new code path: it means the
reference and the shipped policy differ **only** in the number of points, so
nothing else can explain a difference between them.
"""

import argparse
import json
import platform
import time

import numpy as np

from . import policy
from .exact import select_exact
from .obstacle import Obstacle
from .policy import fibonacci_sphere, select

FINE_POINTS = 65536


def sample_obstacles(rng, count, rpz=1.0, span=6.0):
    """A random live conflict: `count` obstacles, at least one of them binding.

    Draws until the current velocity is actually violated, because an encounter
    the law would not engage says nothing about the search that follows.
    """
    heading = np.array([1.0, 0.0, 0.0])
    while True:
        obstacles = [Obstacle(rng.uniform(-span, span, 3),
                              rng.uniform(-1.2, 1.2, 3), rpz)
                     for _ in range(count)]
        if any(o.contains(heading) for o in obstacles):
            return obstacles


def with_lattice(points, function, *args, **kwargs):
    """Run `function` with `policy`'s lattice temporarily replaced."""
    saved = policy._LATTICE
    policy._LATTICE = fibonacci_sphere(points)
    result = function(*args, **kwargs)
    policy._LATTICE = saved

    return result


def optimality(samples, counts, rng):
    """Exact against a 16x-denser lattice, in degrees of turn."""
    rows = []
    # The mean spacing of a golden-angle lattice is about 2/sqrt(N) radians.
    resolution = np.degrees(2.0 / np.sqrt(FINE_POINTS))

    for count in counts:
        deltas, exact_wins, fine_wins = [], 0, 0
        for _ in range(samples):
            obstacles = sample_obstacles(rng, count)
            heading = np.array([1.0, 0.0, 0.0])

            mine = select_exact(heading, obstacles)
            fine = with_lattice(FINE_POINTS, select, heading, obstacles)
            if not (mine.feasible and fine.feasible):
                continue

            # Positive means the exact solver turned less, which is the claim.
            delta = np.degrees(fine.turn - mine.turn)
            deltas.append(delta)
            exact_wins += delta > 0.0
            fine_wins += delta < -resolution

        rows.append({
            "count": count, "samples": len(deltas),
            "fine_lattice_points": FINE_POINTS,
            "fine_lattice_resolution_deg": round(float(resolution), 4),
            "median_turn_saved_deg": round(float(np.median(deltas)), 4),
            "mean_turn_saved_deg": round(float(np.mean(deltas)), 4),
            "worst_turn_lost_deg": round(float(-np.min(deltas)), 4),
            "exact_better": exact_wins,
            "fine_better_beyond_its_resolution": fine_wins,
        })

    return rows


def timing(samples, counts, rng):
    """Wall clock per decision, exact against the shipped 4096-point lattice."""
    rows = []
    for count in counts:
        cases = [sample_obstacles(rng, count) for _ in range(samples)]
        heading = np.array([1.0, 0.0, 0.0])

        started = time.perf_counter()
        for obstacles in cases:
            select(heading, obstacles)
        lattice_ms = 1e3 * (time.perf_counter() - started) / samples

        started = time.perf_counter()
        for obstacles in cases:
            select_exact(heading, obstacles)
        exact_ms = 1e3 * (time.perf_counter() - started) / samples

        rows.append({
            "count": count, "samples": samples,
            "lattice_ms": round(lattice_ms, 4),
            "exact_ms": round(exact_ms, 4),
            "exact_slower_by": round(exact_ms / lattice_ms, 2),
        })

    return rows


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--samples", type=int, default=200)
    parser.add_argument("--timing-samples", type=int, default=40)
    parser.add_argument("--counts", type=int, nargs="+",
                        default=[1, 2, 4, 8, 16, 32])
    parser.add_argument("--out", default="results/multi/exact.json")
    args = parser.parse_args(argv)

    rng = np.random.default_rng(20260802)
    accuracy = optimality(args.samples, args.counts, rng)
    speed = timing(args.timing_samples, args.counts, rng)

    print("\noptimality -- turn saved against a 65536-point lattice (degrees)\n")
    print(f"{'N':>4} {'samples':>8} {'median':>9} {'mean':>9} "
          f"{'worst lost':>11} {'lattice better':>15}")
    for row in accuracy:
        print(f"{row['count']:>4} {row['samples']:>8} "
              f"{row['median_turn_saved_deg']:>9.3f} "
              f"{row['mean_turn_saved_deg']:>9.3f} "
              f"{row['worst_turn_lost_deg']:>11.3f} "
              f"{row['fine_better_beyond_its_resolution']:>15}")

    print("\nspeed -- milliseconds per decision, this desktop\n")
    print(f"{'N':>4} {'lattice':>10} {'exact':>10} {'ratio':>8}")
    for row in speed:
        print(f"{row['count']:>4} {row['lattice_ms']:>10.4f} "
              f"{row['exact_ms']:>10.4f} {row['exact_slower_by']:>8.2f}x")

    results = {
        "generated": time.strftime("%Y-%m-%dT%H:%M:%S"),
        "machine": platform.node(),
        "python": platform.python_version(),
        "criterion": "paper/DIRECTIONS.md section 1",
        "optimality": accuracy,
        "timing": speed,
    }
    with open(args.out, "w") as sink:
        json.dump(results, sink, indent=2)
        sink.write("\n")

    print(f"\n{args.out}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
