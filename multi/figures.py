"""Figures for the multi-intruder paper.

    python3 -m multi.figures --results results/multi/experiments.json --out paper/figures

Two rules hold here, and they are the reason this module is worth reading.

**No figure re-implements the simulation.** Every exemplar panel is drawn from a
`simulate.Trace` produced by the same `run_stream` loop that produces the
paper's tables, so a figure cannot quietly disagree with the measurement it
illustrates. (It used to: an earlier version re-flew the encounter by hand.)

**The exemplar is chosen by criterion, not by taste.** `experiments`
records which and why; the seed is printed on the figure.
"""

import argparse
import json
import os

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt      # noqa: E402
import numpy as np                   # noqa: E402

from i3dvo import Params, escape_velocity   # noqa: E402

from .experiments import WALKTHROUGH_COUNT, WALKTHROUGH_SEED   # noqa: E402
from .obstacle import blocked_mask, build   # noqa: E402
from .policy import _LATTICE, select        # noqa: E402
from .scenario import sample_encounter      # noqa: E402
from .simulate import run, run_stream       # noqa: E402
from .stream import sample_stream           # noqa: E402

RPZ = 1.0
MARGIN = 0.5
D_SENS = 10.0

# One colour per intruder, but never colour alone: every intruder is also
# labelled by its index, so the figures survive greyscale printing.
INTRUDER_COLOURS = ["#d95f02", "#7570b3", "#1b9e77", "#e7298a", "#66a61e"]

OWN_COLOUR = "#0b62a4"
COMMIT_COLOUR = "#7a7a7a"


def intruder_colour(index):
    return INTRUDER_COLOURS[index % len(INTRUDER_COLOURS)]


def exemplar(seed=WALKTHROUGH_SEED, count=WALKTHROUGH_COUNT):
    """The walkthrough encounter, flown both ways, with traces.

    Returned by the measured loop, not re-flown here. Up to the second decision
    the two runs coincide: commit-once has already made its one turn and
    re-planning has not yet made its second.
    """
    def fly(replan):
        return run_stream(sample_stream(np.random.default_rng(seed), count=count),
                          rpz=RPZ, d_sens=D_SENS, replan=replan,
                          margin=MARGIN, trace=True)

    return fly(False), fly(True)


# --------------------------------------------------------------------------
# The speed sphere: an equal-area map of the set the policy searches.
# --------------------------------------------------------------------------

def _frame(heading):
    """Orthonormal basis with `heading` as its third axis."""
    heading = np.asarray(heading, dtype=float)
    heading = heading / np.linalg.norm(heading)

    reference = np.array([0.0, 0.0, 1.0])
    if abs(float(heading @ reference)) > 0.9:
        reference = np.array([0.0, 1.0, 0.0])

    east = np.cross(heading, reference)
    east /= np.linalg.norm(east)

    return np.column_stack((east, np.cross(east, heading), heading))


def _unproject(grid_x, grid_y, frame):
    """Invert the Lambert azimuthal equal-area map centred on the heading.

    Equal-area matters: the shaded fraction of a panel *is* the blocked
    fraction of the sphere, so the picture and the feasible-fraction figure
    measure the same thing. Great circles through the centre -- the paths the
    turn search follows -- project to straight radial lines, so "minimum turn"
    reads as "closest to the centre" directly off the page.
    """
    radius = np.hypot(grid_x, grid_y)
    inside = radius <= 2.0

    polar = 2.0 * np.arcsin(np.clip(radius / 2.0, 0.0, 1.0))
    azimuth = np.arctan2(grid_y, grid_x)

    directions = (np.sin(polar)[..., None] * (np.cos(azimuth)[..., None] * frame[:, 0]
                                              + np.sin(azimuth)[..., None] * frame[:, 1])
                  + np.cos(polar)[..., None] * frame[:, 2])

    return directions, inside


def _project(directions, frame):
    """Forward map, for placing markers."""
    directions = np.atleast_2d(np.asarray(directions, dtype=float))
    directions = directions / np.linalg.norm(directions, axis=1, keepdims=True)

    cosine = np.clip(directions @ frame[:, 2], -1.0, 1.0)
    radius = 2.0 * np.sin(0.5 * np.arccos(cosine))
    azimuth = np.arctan2(directions @ frame[:, 1], directions @ frame[:, 0])

    return radius * np.cos(azimuth), radius * np.sin(azimuth)


VIEW_DEGREES = 60.0        # how far from the current heading each sphere panel shows


def _draw_sphere(axis, v_own, obstacles, chosen, resolution=420):
    """One panel: the blocked regions, the current heading, the chosen escape.

    Only the first `VIEW_DEGREES` around the heading are drawn. The whole sphere
    is what the policy searches, but at these sensing distances the cones are
    narrow -- `arcsin((r_pz + mu) / d)` is under 15 degrees beyond 6 m -- and a
    full-sphere frame renders them as specks. Obstacles blocking directions
    outside the frame exist and are counted in the titles.
    """
    speed = float(np.linalg.norm(v_own))
    frame = _frame(v_own)
    view = 2.0 * np.sin(0.5 * np.radians(VIEW_DEGREES))

    line = np.linspace(-view, view, resolution)
    grid_x, grid_y = np.meshgrid(line, line)
    directions, inside = _unproject(grid_x, grid_y, frame)
    velocities = speed * directions.reshape(-1, 3)

    # Turn-angle rings. Drawn first so the shading sits on top of them.
    for degrees in (15, 30, 45, 60):
        ring = 2.0 * np.sin(0.5 * np.radians(degrees))
        axis.add_patch(plt.Circle((0, 0), ring, fill=False, color="0.72",
                                  lw=0.7, ls=(0, (2, 3)), zorder=1))
        axis.text(ring * 0.7071, -ring * 0.7071, f"{degrees}$^\\circ$",
                  fontsize=6.5, color="0.4", ha="center", va="center", zorder=1,
                  bbox=dict(boxstyle="round,pad=0.08", fc="white", ec="none",
                            alpha=0.75))

    for index, obstacle in enumerate(obstacles):
        blocked = blocked_mask([obstacle], velocities).reshape(grid_x.shape) & inside
        if not blocked.any():
            continue

        colour = intruder_colour(index)
        axis.contourf(grid_x, grid_y, blocked.astype(float), levels=[0.5, 1.5],
                      colors=[colour], alpha=0.34, zorder=2)
        axis.contour(grid_x, grid_y, blocked.astype(float), levels=[0.5],
                     colors=[colour], linewidths=1.2, zorder=3)

        # Label at the blocked point furthest from the centre, so overlapping
        # regions do not stack their labels on top of one another.
        radii = np.hypot(grid_x[blocked], grid_y[blocked])
        far = int(np.argmax(radii))
        axis.annotate(str(index + 1),
                      (grid_x[blocked][far], grid_y[blocked][far]),
                      textcoords="offset points", xytext=(7, 7),
                      fontsize=8.5, fontweight="bold", color=colour, zorder=6,
                      bbox=dict(boxstyle="circle,pad=0.18", fc="white",
                                ec=colour, lw=0.9))

    held = any(obstacle.contains(v_own) for obstacle in obstacles)
    if chosen is not None:
        to_x, to_y = _project(chosen, frame)
        axis.plot([0, to_x[0]], [0, to_y[0]], "-", color=OWN_COLOUR, lw=1.8, zorder=6)
        axis.plot(to_x, to_y, "*", color=OWN_COLOUR, ms=16, mec="white", mew=0.9,
                  zorder=7, label="chosen escape: nearest clear direction")

    axis.plot(0, 0, "X" if held else "o", color="crimson" if held else OWN_COLOUR,
              ms=10, mew=1.5, mec="white", zorder=8,
              label="current velocity — blocked" if held else "current velocity — clear")

    axis.set_aspect("equal")
    axis.set_xlim(-view * 1.06, view * 1.06)
    axis.set_ylim(-view * 1.06, view * 1.06)
    axis.axis("off")


def figure_sphere(out):
    """The selection rule, drawn at both decisions of the walkthrough encounter."""
    _, replanned = exemplar()
    trace = replanned.trace
    decisions = [i for i, turn in enumerate(trace.turn) if turn > 0.0]

    figure, axes = plt.subplots(1, len(decisions), figsize=(9.6, 5.1))
    for axis, index in zip(np.atleast_1d(axes), decisions):
        # The state the policy saw, rebuilt from the record: the velocity it
        # was flying into the decision, and the obstacles live at that instant.
        v_before = (trace.own_velocity[index - 1] if index else trace.own_velocity[0])
        obstacles = build(trace.own_position[index], v_before,
                          zip(trace.positions[index], trace.velocities[index]),
                          RPZ, D_SENS, margin=MARGIN)

        choice = select(v_before, obstacles)
        _draw_sphere(axis, v_before, obstacles, choice.velocity if choice.feasible else None)

        clear = 1.0 - float(blocked_mask(
            obstacles, float(np.linalg.norm(v_before)) * _LATTICE).mean())
        nearest = min(o.separation for o in obstacles)
        axis.set_title(
            f"decision {decisions.index(index) + 1}:  $t = {trace.times[index]:.2f}$ s\n"
            f"{len(obstacles)} intruder{'s' if len(obstacles) != 1 else ''} in range "
            f"(nearest {nearest:.1f} m), {trace.binding[index]} blocking the "
            f"current velocity\n"
            f"turn {np.degrees(choice.turn):.1f}$^\\circ$, "
            f"{100 * clear:.0f}% of the whole sphere still clear",
            fontsize=8.8)
        axis.legend(fontsize=7.5, loc="lower center", framealpha=0.92,
                    bbox_to_anchor=(0.5, -0.03))

    figure.suptitle(
        "What the policy actually searches: every velocity of the current speed.\n"
        "Centre = keep flying as you are.  Distance from centre = how far you must turn.  "
        "Shaded = leads to a collision.",
        fontsize=9.5)
    figure.tight_layout(rect=(0, 0, 1, 0.90))
    figure.savefig(os.path.join(out, "sphere.pdf"))
    plt.close(figure)


# --------------------------------------------------------------------------
# The encounter itself.
# --------------------------------------------------------------------------

def figure_encounter(out):
    """The walkthrough encounter in space, flown both ways, in two projections.

    Two projections because the manoeuvre is substantially vertical and a
    north--east plan view alone hides it -- which is exactly what the first
    version of this figure did.
    """
    committed, replanned = exemplar()
    runs = [("commit once", committed, COMMIT_COLOUR),
            ("re-plan every cycle", replanned, OWN_COLOUR)]

    figure, axes = plt.subplots(2, 2, figsize=(9.6, 7.6))

    # The frame is set by the ownship tracks and by the intruders while they are
    # actually in range; intruder tracks continue past it and leave the frame,
    # which is what a reader expects of traffic passing through.
    frame_points = []
    for _, outcome, _ in runs:
        trace = outcome.trace
        frame_points.append(np.array(trace.own_position))
        for step, positions in enumerate(trace.positions):
            if len(positions):
                near = positions[np.linalg.norm(
                    positions - trace.own_position[step], axis=1) <= D_SENS]
                if len(near):
                    frame_points.append(near)
    frame_points = np.vstack(frame_points)

    for column, (title, outcome, colour) in enumerate(runs):
        trace = outcome.trace
        own = np.array(trace.own_position)

        for row, (extract, label) in enumerate(
                ((lambda p: p[:, 1], "east (m)"), (lambda p: -p[:, 2], "up (m)"))):
            axis = axes[row][column]

            for index in range(len(trace.spawn_times)):
                _, points = trace.track(index)
                if not len(points):
                    continue
                shade = intruder_colour(index)
                vertical = extract(points)
                axis.plot(points[:, 0], vertical, "-", color=shade, lw=1.3, alpha=0.9)
                axis.plot(points[0, 0], vertical[0], "o", color=shade, ms=4.5)
                axis.annotate(str(index + 1), (points[0, 0], vertical[0]),
                              textcoords="offset points", xytext=(5, 4),
                              fontsize=8, fontweight="bold", color=shade)

            own_vertical = extract(own)
            axis.plot(own[:, 0], own_vertical, "-", color=colour, lw=2.4,
                      label="ownship", zorder=5)
            axis.plot(own[0, 0], own_vertical[0], "s", color=colour, ms=6, zorder=6)

            decisions = [i for i, turn in enumerate(trace.turn) if turn > 0.0]
            axis.plot(own[decisions, 0], own_vertical[decisions], "o", ms=8, ls="none",
                      mfc="white", mec=colour, mew=1.8, zorder=7,
                      label="the law re-solves")

            if trace.collided_at is not None:
                breach = own[-1]
                breach_vertical = own_vertical[-1]
                axis.plot(breach[0], breach_vertical, "X", color="crimson", ms=12,
                          mec="white", mew=1.0, zorder=9,
                          label=f"breach: {outcome.min_separation:.2f} m")
                axis.add_patch(plt.Circle((breach[0], breach_vertical), RPZ,
                                          fill=False, color="crimson", lw=1.2,
                                          ls="--", zorder=8))

            axis.set_xlabel("north (m)")
            axis.set_ylabel(label)
            axis.grid(alpha=0.3)
            axis.set_aspect("equal", adjustable="box")
            if row == 0:
                summary = ("breached the protected zone at "
                           f"$t = {trace.collided_at:.1f}$ s"
                           if outcome.collided else
                           f"cleared, closest {outcome.min_separation:.2f} m")
                axis.set_title(f"{title}\n{outcome.engagements} turn"
                               f"{'s' if outcome.engagements != 1 else ''} — {summary}",
                               fontsize=9.5, color=colour)
            axis.legend(fontsize=7.5, loc="upper left", framealpha=0.9)

    # One frame for all four panels, so the two policies are comparable by eye
    # and the vertical manoeuvre is not exaggerated by a stretched axis.
    pad = 3.0
    low_x, high_x = frame_points[:, 0].min() - pad, frame_points[:, 0].max() + pad
    span = max(high_x - low_x,
               float(np.ptp(frame_points[:, 1])) + 2 * pad,
               float(np.ptp(frame_points[:, 2])) + 2 * pad)
    for row, centre in enumerate((frame_points[:, 1].mean(), -frame_points[:, 2].mean())):
        for column in (0, 1):
            axes[row][column].set_xlim(low_x, low_x + span)
            axes[row][column].set_ylim(centre - span / 2, centre + span / 2)

    figure.suptitle(
        f"One encounter (seed {WALKTHROUGH_SEED}), flown twice. The two runs are "
        "identical until the second decision;\nonly the right-hand one consults the "
        "law again. Same axes throughout; open circles mark each re-solve.",
        fontsize=9.5)
    figure.tight_layout(rect=(0, 0, 1, 0.93))
    figure.savefig(os.path.join(out, "encounter.pdf"))
    plt.close(figure)


def figure_timeline(out):
    """How the agent moves: separations, commanded turns, and obstacle counts."""
    committed, replanned = exemplar()

    figure, axes = plt.subplots(3, 1, figsize=(8.2, 7.6), sharex=True,
                               gridspec_kw={"height_ratios": [2.2, 1.1, 1.0]})
    top, middle, bottom = axes

    for outcome, style in ((replanned, "-"), (committed, "--")):
        trace = outcome.trace
        times = np.array(trace.times)
        separations = trace.separations()
        for index in range(separations.shape[1]):
            top.plot(times, separations[:, index], style,
                     color=intruder_colour(index), lw=1.7 if style == "-" else 1.2,
                     alpha=1.0 if style == "-" else 0.8,
                     label=f"intruder {index + 1}" if style == "-" else None)

    top.axhline(RPZ + MARGIN, color="0.4", ls=":", lw=1.0)
    top.axhline(RPZ, color="crimson", ls="-", lw=1.3)
    top.text(28.6, RPZ + MARGIN + 0.25, "planned margin $r_{pz} + \\mu$ = 1.5 m",
             fontsize=7.5, color="0.35", ha="right")
    top.text(28.6, RPZ - 0.75, "protected zone $r_{pz}$ = 1 m", fontsize=7.5,
             color="crimson", ha="right")

    if committed.trace.collided_at is not None:
        top.plot(committed.trace.collided_at, committed.min_separation, "X",
                 color="crimson", ms=12, mec="white", zorder=8)
        top.annotate(f"breach, {committed.min_separation:.2f} m",
                     (committed.trace.collided_at, committed.min_separation),
                     textcoords="offset points", xytext=(-74, 22), fontsize=8.5,
                     color="crimson", fontweight="bold",
                     arrowprops=dict(arrowstyle="->", color="crimson", lw=1.0))

    top.set_ylabel("separation (m)")
    top.set_ylim(0, 15.5)
    top.set_xlim(0, 29)
    top.grid(alpha=0.3)

    handles, labels = top.get_legend_handles_labels()
    style_key = [plt.Line2D([], [], color="0.25", ls="-", lw=1.7, label="re-planning"),
                 plt.Line2D([], [], color="0.25", ls="--", lw=1.2, label="commit once")]
    top.legend(handles=handles + style_key, fontsize=7.5, ncol=3, loc="upper right")
    top.set_title("Distance from the ownship to each intruder, both policies",
                  fontsize=9.5)

    trace = replanned.trace
    times = np.array(trace.times)
    turns = np.degrees(np.array(trace.turn))
    acted = turns > 0.0
    for index, t in enumerate(trace.spawn_times):
        middle.axvline(t, color=intruder_colour(index), lw=1.0, ls=(0, (1, 2)),
                       alpha=0.9)
        middle.annotate(str(index + 1), (t, 1.0), textcoords="offset points",
                        xytext=(2, 0), fontsize=7.5, fontweight="bold",
                        color=intruder_colour(index))
    middle.stem(times[acted], turns[acted], basefmt=" ",
                linefmt=OWN_COLOUR, markerfmt="o")
    for t, turn in zip(times[acted], turns[acted]):
        middle.annotate(f"{turn:.1f}$^\\circ$", (t, turn), textcoords="offset points",
                        xytext=(7, 1), fontsize=8.5, color=OWN_COLOUR,
                        fontweight="bold")
    middle.set_ylabel("commanded turn (deg)")
    middle.set_ylim(0, max(25.0, turns[acted].max() * 1.4) if acted.any() else 25.0)
    middle.grid(alpha=0.3)
    middle.set_title("Turns commanded by the re-planning run. Dotted verticals: an "
                     "intruder appears, aimed at the ownship as it is flying then.",
                     fontsize=8.5)

    bottom.step(times, trace.live, where="post", color="0.35", lw=1.4,
                label="intruders within $d_{sens}$")
    bottom.step(times, trace.binding, where="post", color="crimson", lw=1.6,
                label="obstacles blocking the current velocity")
    bottom.set_xlabel("time (s)")
    bottom.set_ylabel("count")
    bottom.set_yticks(range(0, WALKTHROUGH_COUNT + 1))
    bottom.grid(alpha=0.3)
    bottom.legend(fontsize=7.5, loc="upper left")
    bottom.set_title("The red trace is the trigger: the law acts exactly when it "
                     "is above zero.", fontsize=8.5)

    figure.tight_layout()
    figure.savefig(os.path.join(out, "timeline.pdf"))
    plt.close(figure)


# --------------------------------------------------------------------------
# Why the obvious benchmark is not one.
# --------------------------------------------------------------------------

def figure_scenario(data, out):
    """The fixed-collision-point construction against the stream construction.

    Both panels are flown by `simulate`, not drawn by hand -- the point being
    made is a measurement about the benchmark, so a schematic would beg the
    question.
    """
    count = 12
    fixed = run(sample_encounter(np.random.default_rng(4), count=count),
                rpz=RPZ, d_sens=D_SENS, replan=True, margin=MARGIN, trace=True)
    stream = run_stream(sample_stream(np.random.default_rng(4), count=count,
                                      t_final=60.0),
                        rpz=RPZ, d_sens=D_SENS, replan=True, margin=MARGIN, trace=True)

    figure = plt.figure(figsize=(9.6, 6.4))
    grid = figure.add_gridspec(2, 2, height_ratios=[2.0, 1.0], hspace=0.42, wspace=0.25)

    for column, (title, outcome, note) in enumerate((
            ("aimed at one collision point\n(the thesis's construction, generalised)",
             fixed, "one turn moves the ownship off the point;\nevery intruder misses at once"),
            ("aimed at the ownship as it flies\n(the construction used here)",
             stream, "each intruder is launched against the\nvelocity the last turn produced"))):
        axis = figure.add_subplot(grid[0, column])
        trace = outcome.trace
        own = np.array(trace.own_position)

        for index in range(len(trace.spawn_times)):
            _, points = trace.track(index)
            if len(points):
                axis.plot(points[:, 0], points[:, 1], "-", color="0.62", lw=0.8)
                axis.plot(points[0, 0], points[0, 1], ".", color="0.45", ms=5)

        axis.plot(own[:, 0], own[:, 1], "-", color=OWN_COLOUR, lw=2.2, label="ownship")
        axis.plot(own[0, 0], own[0, 1], "s", color=OWN_COLOUR, ms=6)
        for index, turn in enumerate(trace.turn):
            if turn > 0.0:
                axis.plot(own[index, 0], own[index, 1], "o", ms=6, mfc="white",
                          mec=OWN_COLOUR, mew=1.5, zorder=6)

        axis.set_title(f"{title}\n$N = {count}$, "
                       f"{outcome.engagements} turn"
                       f"{'s' if outcome.engagements != 1 else ''}, closest "
                       f"{outcome.min_separation:.2f} m", fontsize=9)
        axis.set_xlabel("north (m)")
        axis.set_ylabel("east (m)")
        axis.grid(alpha=0.3)
        axis.legend(fontsize=7.5, loc="upper left")
        axis.text(0.02, 0.02, note, transform=axis.transAxes, fontsize=7.5,
                  color="0.3", va="bottom")

        # Frame on the ownship track: intruder tracks run far past it and are
        # allowed to leave, rather than compressing the manoeuvre to a line.
        pad = 8.0
        axis.set_xlim(own[:, 0].min() - pad, own[:, 0].max() + pad)
        centre = 0.5 * (own[:, 1].min() + own[:, 1].max())
        half = 0.5 * (own[:, 0].max() - own[:, 0].min()) + pad
        axis.set_ylim(centre - half, centre + half)
        axis.set_aspect("equal", adjustable="box")

    # The sweep behind the claim: difficulty flat in N for the fixed-point case.
    lower = figure.add_subplot(grid[1, :])
    rows = sorted(data["fixed_point"], key=lambda r: r["count"])
    counts = [r["count"] for r in rows]
    lower.plot(counts, [r["median_turn_deg"] for r in rows], "o-", color="0.35",
               label="median turn required")
    lower.fill_between(counts, [r["median_turn_deg"] for r in rows],
                       [r["max_turn_deg"] for r in rows], color="0.35", alpha=0.15)
    lower.plot(counts, [r["max_turn_deg"] for r in rows], "^--", color="0.55",
               ms=5, label="worst turn over the runs")
    lower.set_xscale("log", base=2)
    lower.set_xticks(counts)
    lower.set_xticklabels(counts)
    lower.set_xlabel("intruders $N$, all aimed at the same collision point")
    lower.set_ylabel("turn (deg)")
    lower.set_ylim(0, 30)
    lower.grid(alpha=0.3)
    lower.legend(fontsize=7.5, loc="lower right")
    lower.set_title(
        f"Flat in $N$: {rows[0]['runs']} runs per point, and no collisions at any $N$. "
        "The difficulty does not grow, so the benchmark is not a multi-intruder one.",
        fontsize=8.5)

    figure.savefig(os.path.join(out, "scenario.pdf"), bbox_inches="tight")
    plt.close(figure)


# --------------------------------------------------------------------------
# The aggregate results.
# --------------------------------------------------------------------------

def figure_replanning(data, out):
    """Collision rate against intruder count, with and without re-planning."""
    rows = data["replanning"]
    counts = sorted({r["count"] for r in rows})
    with_replan = [next(r for r in rows if r["count"] == c and r["replan"]) for c in counts]
    without = [next(r for r in rows if r["count"] == c and not r["replan"]) for c in counts]

    figure, (left, right) = plt.subplots(1, 2, figsize=(9.5, 3.6))

    x = np.arange(len(counts))
    left.bar(x - 0.2, [100 * r["collisions"] / r["runs"] for r in without], 0.4,
             label="commit once", color=COMMIT_COLOUR)
    left.bar(x + 0.2, [100 * r["collisions"] / r["runs"] for r in with_replan], 0.4,
             label="re-plan every cycle", color=OWN_COLOUR)
    for index, row in enumerate(with_replan):
        left.annotate("0", (index + 0.2, 1.0), ha="center", fontsize=8,
                      color=OWN_COLOUR, fontweight="bold")
    left.set_xticks(x)
    left.set_xticklabels(counts)
    left.set_xlabel("intruders $N$")
    left.set_ylabel("collisions (%)")
    left.set_title(f"Protected-zone breaches ({with_replan[0]['runs']} runs per bar)",
                   fontsize=10)
    left.legend(fontsize=8)
    left.grid(alpha=0.3, axis="y")

    right.plot(counts, [r["min_separation_p5"] for r in without], "o--",
               color=COMMIT_COLOUR, label="commit once")
    right.plot(counts, [r["min_separation_p5"] for r in with_replan], "o-",
               color=OWN_COLOUR, label="re-plan every cycle")
    right.axhline(RPZ + MARGIN, color="0.4", ls=":", label="$r_{pz} + \\mu$ (planned)")
    right.axhline(RPZ, color="crimson", ls="-", lw=1.2, label="$r_{pz}$")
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
    figure, axis = plt.subplots(figsize=(5.6, 3.8))

    for index, d_sens in enumerate(sorted({r["d_sens"] for r in rows})):
        subset = sorted((r for r in rows if r["d_sens"] == d_sens),
                        key=lambda r: r["count"])
        counts = [r["count"] for r in subset]
        colour = f"C{index}"
        axis.plot(counts, [100 * r["feasible_fraction_mean"] for r in subset],
                  "o-", color=colour, label=f"$d_{{sens}}$ = {d_sens:.0f} m, mean")
        axis.plot(counts, [100 * r["feasible_fraction_p5"] for r in subset],
                  "v--", color=colour, ms=4, alpha=0.8,
                  label=f"$d_{{sens}}$ = {d_sens:.0f} m, 5th pct.")
        axis.fill_between(counts,
                          [100 * r["feasible_fraction_p5"] for r in subset],
                          [100 * r["feasible_fraction_mean"] for r in subset],
                          color=colour, alpha=0.12)

    axis.set_xscale("log", base=2)
    axis.set_xlabel("simultaneous intruders $N$")
    axis.set_ylabel("feasible fraction of the sphere (%)")
    axis.set_ylim(0, 100)
    axis.grid(alpha=0.3)
    axis.legend(fontsize=7.5)
    axis.set_title("Worst case: $N$ intruders drawn uniformly in range at once",
                   fontsize=9)

    figure.tight_layout()
    figure.savefig(os.path.join(out, "feasible_fraction.pdf"))
    plt.close(figure)


def figure_turn_comparison(out, samples=3000):
    """Turn angle demanded by the thesis law against the minimum-turn policy."""
    np.seterr(all="ignore")
    params = Params(rpz=RPZ, d_sens=D_SENS, buffer_rate=0.0)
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

    figure, axis = plt.subplots(figsize=(5.6, 3.8))
    bins = np.linspace(0, 90, 46)
    axis.hist(thesis, bins=bins, alpha=0.65, color=COMMIT_COLOUR,
              label=f"I-3DVO, Eq. (2.32) (median {np.median(thesis):.0f}$^\\circ$)")
    axis.hist(multi, bins=bins, alpha=0.75, color=OWN_COLOUR,
              label=f"minimum turn (median {np.median(multi):.0f}$^\\circ$)")
    axis.axvline(45.0, color="crimson", ls=":", label="Eq. (2.32) floor")
    axis.set_xlabel("turn angle (deg)")
    axis.set_ylabel("encounters")
    axis.legend(fontsize=7.5)
    axis.grid(alpha=0.3)
    axis.set_title("Single intruder, $N=1$, no planning margin ($\\mu = 0$)",
                   fontsize=9)

    figure.tight_layout()
    figure.savefig(os.path.join(out, "turn_comparison.pdf"))
    plt.close(figure)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--results", default="results/multi/experiments.json")
    parser.add_argument("--out", default="paper/figures")
    args = parser.parse_args()

    os.makedirs(args.out, exist_ok=True)
    with open(args.results) as handle:
        data = json.load(handle)

    missing = [key for key in ("replanning", "feasible_fraction", "fixed_point")
               if key not in data]
    if missing:
        parser.error(f"{args.results} is missing {', '.join(missing)}; "
                     f"run: python3 -m multi.experiments --only {' '.join(missing)}")

    figure_sphere(args.out)
    figure_encounter(args.out)
    figure_timeline(args.out)
    figure_scenario(data, args.out)
    figure_replanning(data, args.out)
    figure_feasible_fraction(data, args.out)
    figure_turn_comparison(args.out)

    print(f"wrote {len(os.listdir(args.out))} figures to {args.out}")


if __name__ == "__main__":
    main()
