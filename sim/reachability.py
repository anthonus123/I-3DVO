"""Is a Table 2.2 cell reachable at all, or only mis-tuned?

    python3 -m sim.reachability --d-sens 2 --runs 200

A sweep over controller settings fitted to a discrepant cell is a curve fit.
This asks a different and falsifiable question: **hold the law fixed and remove
the ownship's transient entirely.** The kinematic ownship is snapped onto its
target every step, so it is the zero-transient limit of the same avoidance law
and therefore the ceiling any dynamic controller can approach but not pass.

If the kinematic ownship clears a cell and no dynamic setting comes near the
printed number, that cell is not reachable with this controller family, and no
amount of further tuning will change it. That is a claim about the thesis, so
it needs this evidence rather than an exhausted search.

The physical argument the measurement tests, for `d_sens = 2` m: the ownship
has roughly 1 s from detection to closest approach and needs about 1 m of
lateral displacement, against a velocity time constant measured here at ~1 s.

Divergence D15 is why `velocity_saturation` is swept rather than assumed:
`main.m` gives I-3DVO 3 m/s and the baseline 10, where Table 2.1 prints 10 for
both, and the difference is large.
"""

import argparse

import numpy as np

from i3dvo.velocity_obstacle import Params

from .integrator import DYNAMIC, KINEMATIC, simulate
from .scenario import sample_encounter
from .velocity_obstacle import METHOD_OPTIMAL, METHOD_TWELVE

# Well outside anything `main.m` or Table 2.1 uses, on both sides, so a failure
# to reach the printed value is not a failure to search far enough.
SATURATIONS = (0.5, 1.0, 2.0, 3.0, 5.0, 10.0, 50.0)


def collision_rate(runs, params, model, seed, **kwargs):
    rng = np.random.default_rng(seed)
    collisions = 0
    for _ in range(runs):
        run = simulate(sample_encounter(rng), params, model=model, **kwargs)
        collisions += int(run.collided)

    return collisions


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--d-sens", type=float, default=2.0)
    parser.add_argument("--runs", type=int, default=200)
    parser.add_argument("--seed", type=int, default=20260731)
    parser.add_argument("--method", choices=("optimal", "twelve"), default="optimal")
    parser.add_argument("--printed", type=float, default=None,
                        help="the printed count, for reference (out of 500)")
    args = parser.parse_args()

    np.seterr(all="ignore")
    method = METHOD_OPTIMAL if args.method == "optimal" else METHOD_TWELVE
    params = Params(rpz=1.0, n_vertices=100, d_sens=args.d_sens)
    n = args.runs

    header = f"d_sens = {args.d_sens:g} m, method = {args.method}, n = {n}"
    if args.printed is not None:
        header += f".  Thesis prints {args.printed:g}/500 = {args.printed / 5:.1f} %"
    print(header + "\n")
    print(f"{'ownship':42s} {'collisions':>11s} {'rate':>7s}")

    kinematic = collision_rate(n, params, KINEMATIC, args.seed, method=method)
    print(f"{'kinematic (zero transient, the ceiling)':42s} "
          f"{kinematic:11d} {kinematic / n:7.1%}")

    for saturation in SATURATIONS:
        count = collision_rate(n, params, DYNAMIC, args.seed, method=method,
                               velocity_saturation=saturation)
        note = ""
        if saturation == 3.0:
            note = "  <- main.m, I-3DVO"
        elif saturation == 10.0:
            note = "  <- main.m baseline, and Table 2.1 for both"
        print(f"{'dynamic, velocity_saturation = ' + f'{saturation:g}':42s} "
              f"{count:11d} {count / n:7.1%}{note}")

    for saturation in (1.0, 3.0, 10.0):
        count = collision_rate(n, params, DYNAMIC, args.seed, method=method,
                               velocity_saturation=saturation,
                               replan_gate=np.inf)
        print(f"{'dynamic, sat = ' + f'{saturation:g}' + ', re-plan every step':42s} "
              f"{count:11d} {count / n:7.1%}")


if __name__ == "__main__":
    main()
