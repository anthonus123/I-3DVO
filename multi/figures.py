"""Figures for the multi-intruder paper, drawn from `experiments.json`.

    python3 -m multi.figures --results results/multi/experiments.json --out paper/figures

Every panel is drawn from the measured JSON, never from numbers typed into the
plotting code, so a figure cannot drift from the table it illustrates.
"""

import argparse
import json
import os

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt      # noqa: E402
import numpy as np                   # noqa: E402

from i3dvo import Params, escape_velocity   # noqa: E402

from .obstacle import build                # noqa: E402
from .policy import select                 # noqa: E402
from .stream import launch, sample_stream  # noqa: E402


def figure_replanning(data, out):
    """Collision rate against intruder count, with and without re-planning."""
    rows = data["replanning"]
    counts = sorted({r["count"] for r in rows})
    with_replan = [next(r for r in rows if r["count"] == c and r["replan"]) for c in counts]
    without = [next(r for r in rows if r["count"] == c and not r["replan"]) for c in counts]

    figure, (left, right) = plt.subplots(1, 2, figsize=(9.5, 3.6))

    x = np.arange(len(counts))
    left.bar(x - 0.2, [100 * r["collisions"] / r["runs"] for r in without], 0.4,
             label="commit once", color="0.55")
    left.bar(x + 0.2, [100 * r["collisions"] / r["runs"] for r in with_replan], 0.4,
             label="re-plan every cycle", color="C0")
    left.set_xticks(x)
    left.set_xticklabels(counts)
    left.set_xlabel("intruders $N$")
    left.set_ylabel("collisions (%)")
    left.set_title("Protected-zone breaches", fontsize=10)
    left.legend(fontsize=8)
    left.grid(alpha=0.3, axis="y")

    right.plot(counts, [r["min_separation_p5"] for r in without], "o--",
               color="0.55", label="commit once")
    right.plot(counts, [r["min_separation_p5"] for r in with_replan], "o-",
               color="C0", label="re-plan every cycle")
    right.axhline(1.0, color="crimson", ls=":", label="$r_{pz}$")
    right.set_xlabel("intruders $N$")
    right.set_ylabel("5th-percentile miss (m)")
    right.set_title("Worst-case separation", fontsize=10)
    right.legend(fontsize=8)
    right.grid(alpha=0.3)

    figure.tight_layout()
    figure.savefig(os.path.join(out, "replanning.pdf"))
    plt.close(figure)


def figure_feasible_fraction(data, out):
    """How much of the speed sphere survives, against N and sensing distance."""
    rows = data["feasible_fraction"]
    figure, axis = plt.subplots(figsize=(5.2, 3.6))

    for index, d_sens in enumerate(sorted({r["d_sens"] for r in rows})):
        subset = sorted((r for r in rows if r["d_sens"] == d_sens),
                        key=lambda r: r["count"])
        counts = [r["count"] for r in subset]
        axis.plot(counts, [100 * r["feasible_fraction_mean"] for r in subset],
                  "o-", color=f"C{index}", label=f"$d_{{sens}}$ = {d_sens:.0f} m")
        axis.fill_between(counts,
                          [100 * r["feasible_fraction_p5"] for r in subset],
                          [100 * r["feasible_fraction_mean"] for r in subset],
                          color=f"C{index}", alpha=0.15)

    axis.set_xscale("log", base=2)
    axis.set_xlabel("intruders $N$")
    axis.set_ylabel("feasible fraction of the sphere (%)")
    axis.set_ylim(0, 100)
    axis.grid(alpha=0.3)
    axis.legend(fontsize=8)
    axis.set_title("Shaded band: mean down to 5th percentile", fontsize=9)

    figure.tight_layout()
    figure.savefig(os.path.join(out, "feasible_fraction.pdf"))
    plt.close(figure)


def figure_turn_comparison(out, samples=3000):
    """Turn angle demanded by the thesis law against the minimum-turn policy."""
    np.seterr(all="ignore")
    params = Params(rpz=1.0, d_sens=10.0, buffer_rate=0.0)
    rng = np.random.default_rng(20260731)
    own_velocity = np.array([1.0, 0.0, 0.0])

    multi, thesis = [], []
    for _ in range(samples):
        direction = rng.normal(size=3)
        direction /= np.linalg.norm(direction)
        if direction[0] < 0.2:
            continue
        position = rng.uniform(3.0, 9.5) * direction
        velocity = own_velocity - rng.uniform(0.8, 2.5) * direction

        solution = escape_velocity(np.zeros(3), own_velocity, position, velocity, params)
        if not solution.engaged:
            continue

        obstacles = build(np.zeros(3), own_velocity, [(position, velocity)],
                          params.rpz, params.d_sens, margin=0.0)
        choice = select(own_velocity, obstacles)
        multi.append(np.degrees(choice.turn))
        thesis.append(abs(np.degrees(solution.turn_angle)))

    figure, axis = plt.subplots(figsize=(5.2, 3.6))
    bins = np.linspace(0, 90, 46)
    axis.hist(thesis, bins=bins, alpha=0.65, color="0.55",
              label=f"I-3DVO, Eq. (2.32) (median {np.median(thesis):.0f}$^\\circ$)")
    axis.hist(multi, bins=bins, alpha=0.75, color="C0",
              label=f"minimum turn (median {np.median(multi):.0f}$^\\circ$)")
    axis.axvline(45.0, color="crimson", ls=":", label="Eq. (2.32) floor")
    axis.set_xlabel("turn angle (deg)")
    axis.set_ylabel("encounters")
    axis.legend(fontsize=7.5)
    axis.grid(alpha=0.3)
    axis.set_title("Single intruder, $N=1$, no planning margin", fontsize=9)

    figure.tight_layout()
    figure.savefig(os.path.join(out, "turn_comparison.pdf"))
    plt.close(figure)


def figure_example_encounter(out, count=4, seed=11):
    """One stream encounter flown twice: committing once, and re-planning."""
    figure, axes = plt.subplots(1, 2, figsize=(9.5, 4.0))

    for axis, replan in zip(axes, (False, True)):
        rng = np.random.default_rng(seed)
        stream = sample_stream(rng, count=count)

        # Re-fly by hand so the tracks can be drawn.
        x_own = np.array(stream.x_own, dtype=float)
        v_own = np.array(stream.v_own, dtype=float)
        step = stream.t_step
        steps = int(round(stream.t_final / step))
        live_x, live_v, pending, committed = [], [], 0, False
        own_track, intruder_tracks = [x_own.copy()], {}

        for index in range(steps):
            t = index * step
            while pending < stream.count and stream.spawn_times[pending] <= t:
                launched = launch(stream, pending, x_own, v_own)
                if launched is not None:
                    live_x.append(launched[0])
                    live_v.append(launched[1])
                    intruder_tracks[len(live_x) - 1] = [launched[0].copy()]
                pending += 1

            if live_x:
                x_int = np.array(live_x)
                v_int = np.array(live_v)
                if np.linalg.norm(x_int - x_own, axis=1).min() <= 1.0:
                    break
                if replan or not committed:
                    obstacles = build(x_own, v_own, zip(x_int, v_int), 1.0, 10.0,
                                      0.0, step, margin=0.5)
                    choice = select(v_own, obstacles)
                    if choice.engaged and choice.feasible:
                        v_own = choice.velocity
                        committed = True
                live_x = list(x_int + v_int * step)
                live_v = list(v_int)
                for key, track in intruder_tracks.items():
                    if key < len(live_x):
                        track.append(live_x[key].copy())

            x_own = x_own + v_own * step
            own_track.append(x_own.copy())

        track = np.array(own_track)
        axis.plot(track[:, 0], track[:, 1], color="C0", lw=2.0, label="ownship")
        for key, points in intruder_tracks.items():
            points = np.array(points)
            axis.plot(points[:, 0], points[:, 1], color="0.6", lw=1.0)
            axis.plot(points[0, 0], points[0, 1], ".", color="0.4", ms=6)

        axis.set_aspect("equal")
        axis.set_xlabel("north (m)")
        axis.set_ylabel("east (m)")
        axis.grid(alpha=0.3)
        axis.set_title("re-plan every cycle" if replan else "commit once", fontsize=10)
        axis.legend(fontsize=8, loc="upper left")

    figure.tight_layout()
    figure.savefig(os.path.join(out, "example_encounter.pdf"))
    plt.close(figure)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--results", default="results/multi/experiments.json")
    parser.add_argument("--out", default="paper/figures")
    args = parser.parse_args()

    os.makedirs(args.out, exist_ok=True)
    with open(args.results) as handle:
        data = json.load(handle)

    figure_replanning(data, args.out)
    figure_feasible_fraction(data, args.out)
    figure_turn_comparison(args.out)
    figure_example_encounter(args.out)

    print(f"wrote {len(os.listdir(args.out))} figures to {args.out}")


if __name__ == "__main__":
    main()
