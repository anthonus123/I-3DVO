"""Every measurement the multi-intruder paper reports, in one runnable place.

    python3 -m multi.experiments --out results/multi

Nothing in the paper is asserted; each number here is produced by this module
and written to JSON beside the figures. The repo's standing rule applies: a
result quoted as the thesis's is the thesis's, and a result quoted as measured
carries the machine and the date.
"""

import argparse
import json
import os
import platform
import sys
import datetime

import numpy as np

from i3dvo import Params, escape_velocity

from .obstacle import blocked_mask, build
from .policy import _LATTICE, select
from .simulate import run_stream
from .stream import sample_stream

SEED = 20260731


def experiment_replanning(runs=400, counts=(1, 2, 3, 4, 6, 8), d_sens=10.0):
    """Continuous re-planning against commit-once, over intruder count.

    Commit-once is what `ode4.m`'s 1e-5 gate produces in practice: the dynamic
    ownship's velocity error never re-crosses the threshold inside a run, so
    each run commands exactly one escape velocity (`CLAUDE.md`).
    """
    rows = []
    for count in counts:
        for replan in (True, False):
            rng = np.random.default_rng(SEED)
            outcomes = [run_stream(sample_stream(rng, count=count), d_sens=d_sens,
                                   replan=replan) for _ in range(runs)]
            separations = [o.min_separation for o in outcomes]
            rows.append({
                "count": count, "replan": replan, "runs": runs,
                "collisions": sum(o.collided for o in outcomes),
                "min_separation_p5": round(float(np.percentile(separations, 5)), 3),
                "min_separation_median": round(float(np.median(separations)), 3),
                "engagements_median": float(np.median([o.engagements for o in outcomes])),
                "infeasible_runs": sum(o.infeasible_steps > 0 for o in outcomes),
                "max_binding": max(o.max_binding for o in outcomes),
            })
    return rows


def experiment_density(runs=200, counts=(8, 16, 32, 64), sensing=(10.0, 15.0)):
    """Arrival COUNT over a 60 s window -- which is not simultaneous density.

    `max_live` is recorded for exactly that reason. Launching 64 intruders over
    a minute does not put 64 inside the sensing sphere at once, and reporting
    the schedule size as though it were the density would overstate what the
    method was asked to do. `experiment_feasible_fraction` is the simultaneous
    measurement; this one is the temporal one, and the two must not be read as
    the same axis.
    """
    rows = []
    for count in counts:
        for d_sens in sensing:
            rng = np.random.default_rng(SEED)
            outcomes = [run_stream(sample_stream(rng, count=count, t_final=60.0),
                                   d_sens=d_sens, replan=True) for _ in range(runs)]
            rows.append({
                "count": count, "d_sens": d_sens, "runs": runs,
                "collisions": sum(o.collided for o in outcomes),
                "infeasible_runs": sum(o.infeasible_steps > 0 for o in outcomes),
                "max_binding": max(o.max_binding for o in outcomes),
                "max_turn_deg": round(float(np.degrees(max(o.max_turn for o in outcomes))), 1),
                "max_live": max(o.max_live for o in outcomes),
                "median_live": float(np.median([o.max_live for o in outcomes])),
                "min_separation_p5": round(float(np.percentile(
                    [o.min_separation for o in outcomes], 5)), 3),
            })
    return rows


def experiment_single_intruder(samples=4000, margins=(0.0, 0.5)):
    """The N = 1 case against `i3dvo`, which is the validated reference.

    Two claims are tested: that the multi-intruder policy leaves the collision
    cone as reliably as the thesis law does, and how much less it turns to do
    it. The thesis's extra turn is deliberate -- Eq (2.32) overturns to absorb
    the ownship's transient -- so the margin-zero row is the pure geometric
    comparison and the margin-0.5 row is the like-for-like one.
    """
    np.seterr(all="ignore")
    params = Params(rpz=1.0, d_sens=10.0, buffer_rate=0.0)

    rows = []
    for margin in margins:
        rng = np.random.default_rng(SEED)
        engaged = 0
        clear_multi = clear_thesis = 0
        turns_multi, turns_thesis = [], []

        for _ in range(samples):
            own_position, own_velocity = np.zeros(3), np.array([1.0, 0.0, 0.0])
            separation = rng.uniform(3.0, 9.5)
            direction = rng.normal(size=3)
            direction /= np.linalg.norm(direction)
            if direction[0] < 0.2:            # keep the intruder ahead (D8's domain)
                continue

            intruder_position = separation * direction
            intruder_velocity = own_velocity - rng.uniform(0.8, 2.5) * direction

            solution = escape_velocity(own_position, own_velocity,
                                       intruder_position, intruder_velocity, params)
            if not solution.engaged:
                continue

            engaged += 1
            obstacles = build(own_position, own_velocity,
                              [(intruder_position, intruder_velocity)],
                              params.rpz, params.d_sens, margin=margin)
            # Safety is judged against the true protected zone, not the
            # inflated one used for planning.
            strict = build(own_position, own_velocity,
                           [(intruder_position, intruder_velocity)],
                           params.rpz, params.d_sens, margin=0.0)

            choice = select(own_velocity, obstacles)
            if choice.feasible and not blocked_mask(strict, choice.velocity[None, :])[0]:
                clear_multi += 1
            if not blocked_mask(strict, solution.v_target[None, :])[0]:
                clear_thesis += 1

            turns_multi.append(float(np.degrees(choice.turn)))
            turns_thesis.append(float(abs(np.degrees(solution.turn_angle))))

        rows.append({
            "margin": margin, "engaged": engaged,
            "clear_multi": clear_multi, "clear_thesis": clear_thesis,
            "turn_multi_median_deg": round(float(np.median(turns_multi)), 2),
            "turn_thesis_median_deg": round(float(np.median(turns_thesis)), 2),
            "multi_turns_no_more_often": round(float(np.mean(
                np.array(turns_multi) <= np.array(turns_thesis) + 1e-9)), 4),
        })

    return rows


def experiment_feasible_fraction(samples=400, counts=(1, 2, 4, 8, 16, 32, 64),
                                 sensing=(10.0, 15.0), rpz=1.0, margin=0.5):
    """What fraction of the speed sphere the obstacles actually remove.

    This is the geometric quantity behind the scaling result, and it is why
    large sensing distances are the tractable regime: the cone half angle is
    `arcsin(r_pz / d)`, so obstacles seen from far away are narrow and remove
    little. It is computed by counting lattice points, so it inherits the same
    resolution the policy searches at.
    """
    rng = np.random.default_rng(SEED)
    rows = []

    for d_sens in sensing:
        for count in counts:
            fractions = []
            for _ in range(samples):
                own_velocity = np.array([1.0, 0.0, 0.0])
                intruders = []
                for _ in range(count):
                    direction = rng.normal(size=3)
                    direction /= np.linalg.norm(direction)
                    separation = rng.uniform(rpz + margin + 0.5, d_sens)
                    position = separation * direction
                    intruders.append((position,
                                      own_velocity - rng.uniform(0.8, 2.5) * direction))

                obstacles = build(np.zeros(3), own_velocity, intruders,
                                  rpz, d_sens, margin=margin)
                blocked = blocked_mask(obstacles, _LATTICE)
                fractions.append(1.0 - float(blocked.mean()))

            rows.append({
                "count": count, "d_sens": d_sens,
                "feasible_fraction_mean": round(float(np.mean(fractions)), 4),
                "feasible_fraction_p5": round(float(np.percentile(fractions, 5)), 4),
                "empty_fraction": round(float(np.mean(np.array(fractions) <= 0.0)), 4),
            })

    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", default="results/multi")
    parser.add_argument("--quick", action="store_true",
                        help="smaller samples, for checking the plumbing")
    args = parser.parse_args()

    os.makedirs(args.out, exist_ok=True)
    scale = 0.1 if args.quick else 1.0

    payload = {
        "generated": datetime.datetime.now().isoformat(timespec="seconds"),
        "machine": platform.node(),
        "python": sys.version.split()[0],
        "numpy": np.__version__,
        "seed": SEED,
        "replanning": experiment_replanning(runs=int(400 * scale)),
        "single_intruder": experiment_single_intruder(samples=int(4000 * scale)),
        "density": experiment_density(runs=int(200 * scale)),
        "feasible_fraction": experiment_feasible_fraction(samples=int(400 * scale)),
    }

    path = os.path.join(args.out, "experiments.json")
    with open(path, "w") as handle:
        json.dump(payload, handle, indent=2)
    print(f"wrote {path}")

    for row in payload["replanning"]:
        print(f"  N={row['count']:2d} replan={str(row['replan']):5s} "
              f"collisions {row['collisions']:3d}/{row['runs']}")


if __name__ == "__main__":
    main()
