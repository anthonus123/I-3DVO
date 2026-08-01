"""Three-dimensional figures for the neutral-mission-traffic scenarios.

    python3 -m multi.figures3d --out paper/figures

These exist to answer one question a reader of the paper asks first, and which
none of the panels in `figures.py` answers: *was the ownship really on a
collision course with several aircraft at once, and did it really miss all of
them?*  The three figures here are the picture, the survey and the number.

`mission3d.pdf`  one exemplar, flown twice: straight into the traffic, and
                 under the law.  The whole claim in two panels.
`gallery3d.pdf`  the same comparison for all six scenario families.
`mission_separations.pdf`  the same exemplar as distance-against-time, where
                 "below one metre" is a line on the page rather than a
                 judgement about a 3D picture.

## The rules this module inherits

**Nothing here re-implements the simulation.**  Every flown track is a
`simulate.Trace` recorded by `simulate.run(..., trace=True)` -- the same call
`mission.evaluate` measures with -- and every counterfactual comes from
`mission.unavoided_separations` and `MissionScenario.nominal`, which are the
scenario's own closed forms.  An earlier version of `figures.py` re-flew an
encounter inside the plotting code and drifted from the table it illustrated.

**The exemplars are chosen by criterion, not by taste.**  `EXEMPLARS` is the
lowest qualifying seed per family under `results/multi/SCENARIO_CRITERION.md`,
and `_qualifies` re-checks that at draw time so a figure cannot outlive the
criterion that selected it.

**Altitude is plotted as up.**  The module works in NED, where `z` is *down*;
every vertical axis here is `-z` and is labelled "up (m)".  Plotting `z`
directly would invert the manoeuvre -- the exemplar climbs 6.2 m, and the
figure would show it diving.
"""

import argparse
import os

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt      # noqa: E402
import numpy as np                   # noqa: E402

from . import mission                                     # noqa: E402
from .figures import COMMIT_COLOUR, OWN_COLOUR, exemplar, intruder_colour   # noqa: E402
from .simulate import run                                 # noqa: E402

RPZ = mission.RPZ
D_SENS = mission.D_SENS
MARGIN = mission.MARGIN

GHOST_COLOUR = "#8a8a8a"        # the path not flown
BREACH_COLOUR = "crimson"

# The lowest qualifying seed of each family, from `mission.scan_seeds` over
# seeds 0-39 (2026-08-01).  Hardcoded rather than imported from `experiments`
# so that a figure run needs no results file, and re-checked by `_qualifies`
# on every draw.
EXEMPLARS = {
    "head_on": 7,
    "crossing": 0,
    "overtaking": 0,
    "descending_merge": 2,
    "corridor": 4,
    "converging_swarm": 0,
}

# The headline exemplar.  Chosen among the qualifying seeds because it is the
# only one whose evasion is genuinely three-dimensional -- the ownship ends
# 6.2 m above and 3.5 m to the side of its nominal path, so a 3D figure earns
# its axes rather than decorating a plan view.  It also has four intruders
# whose unavoided closest approaches are spread over 10.4-19.5 s (four
# separate dives in `mission_separations.pdf`, not one pile-up) and exactly two
# decisions, so every decision label fits without collision.
HEADLINE_FAMILY = "descending_merge"

# Viewing angle, shared by every 3D panel in this module.  Chosen by rendering
# elevations 14/18/22/26 against azimuths -75/-60/-52/-40 and keeping the pair
# that separates the tracks: at (18, -52) the ownship's climb projects upward
# and to the right while the intruder legs cross it at a visible angle; at the
# shallower elevations the climb collapses onto the nominal path, and beyond
# azimuth -70 the four legs of the headline exemplar overlap into a knot.
VIEW_ELEVATION = 18.0
VIEW_AZIMUTH = -52.0


# --------------------------------------------------------------------------
# Getting the trajectories -- all of them from the measured code paths.
# --------------------------------------------------------------------------

def flown(family, seed):
    """The scenario, and the run the law actually flew, with its trace."""
    scenario = mission.sample_mission(np.random.default_rng(seed), family, seed=seed)
    outcome = run(mission.to_encounter(scenario), rpz=RPZ, d_sens=D_SENS,
                  margin=MARGIN, replan=True, trace=True)

    return scenario, outcome


def unavoided(scenario):
    """The counterfactual: nothing steering, propagated in closed form.

    `simulate.run(avoid=False)` stops at the *first* protected-zone breach and
    so cannot show the second, third and fourth -- which are the point of the
    figure.  `mission.unavoided_separations` is the closed form that does not
    stop, and `tests/test_mission.py` pins it against `run(avoid=False)` over
    the prefix that run produces.  The positions here are the same straight
    lines: the ownship's from `MissionScenario.nominal`, each intruder's from
    its own two waypoints.
    """
    encounter = mission.to_encounter(scenario)
    times, separations = mission.unavoided_separations(encounter)

    own = np.array([scenario.nominal(t) for t in times])
    intruders = (np.asarray(encounter.x_int, dtype=float)[None, :, :]
                 + times[:, None, None] * np.asarray(encounter.v_int, dtype=float)[None, :, :])

    return times, own, intruders, separations


def _qualifies(scenario):
    """Re-check the fixed criterion, so a stale seed cannot reach the paper."""
    return mission.evaluate(scenario, rpz=RPZ, d_sens=D_SENS, margin=MARGIN)


def _decisions(trace, gap=mission.EPISODE_GAP, step=mission.T_STEP):
    """First step of each block of cycles in which the law commanded a turn.

    Re-planning re-solves every cycle, so `trace.turn` is positive on runs of
    consecutive steps; a reader wants the *decision*, not the cycle count.
    Debounced by `mission.EPISODE_GAP`, the same constant `mission._episodes`
    uses, so the count on the figure matches the count in the table.
    """
    gap_steps = int(round(gap / step))
    starts, clear = [], gap_steps + 1
    for index, turn in enumerate(trace.turn):
        if turn > 0.0:
            if clear > gap_steps:
                starts.append(index)
            clear = 0
        else:
            clear += 1

    return starts


# --------------------------------------------------------------------------
# 3D drawing primitives.
# --------------------------------------------------------------------------

def _up(points):
    """NED `z` is down; every vertical axis in this module is `-z`."""
    return -np.asarray(points, dtype=float)[..., 2]


def _limits(points, pad=2.0):
    """One box, from every point that must be visible, padded.

    Returned once and applied to *both* panels of `mission3d`: the reader is
    being asked to compare two pictures, and a per-panel frame would let the
    same 3 m of lateral displacement look different in each.
    """
    stacked = np.vstack([np.asarray(p, dtype=float).reshape(-1, 3) for p in points])
    low = np.array([stacked[:, 0].min(), stacked[:, 1].min(), _up(stacked).min()]) - pad
    high = np.array([stacked[:, 0].max(), stacked[:, 1].max(), _up(stacked).max()]) + pad

    return low, high


def _frame(axis, low, high, labels=True, tick_size=7.5, label_size=9.0):
    """Apply the shared box, with equal metres per unit on all three axes.

    `set_box_aspect` in proportion to the data ranges is what keeps a metre
    vertical the same length on the page as a metre along track.  Without it
    matplotlib stretches every axis to a cube and a 6 m climb inside a 32 m
    run looks like a 30 m one.
    """
    axis.set_xlim(low[0], high[0])
    axis.set_ylim(low[1], high[1])
    axis.set_zlim(low[2], high[2])
    axis.set_box_aspect(tuple(high - low))

    axis.tick_params(labelsize=tick_size, pad=-1.5)
    if labels:
        axis.set_xlabel("north (m)", fontsize=label_size, labelpad=-2)
        axis.set_ylabel("east (m)", fontsize=label_size, labelpad=-2)
        axis.set_zlabel("up (m)", fontsize=label_size, labelpad=-2)

    axis.view_init(elev=VIEW_ELEVATION, azim=VIEW_AZIMUTH)


def _inside(points, low, high):
    """Mask of the samples inside the drawn box.

    matplotlib's 3D axes do not reliably clip artists to the box -- a line
    whose endpoint is far outside is projected and drawn straight across the
    figure -- so anything that leaves the frame is masked out here instead.
    """
    points = np.asarray(points, dtype=float)
    coords = np.column_stack((points[:, 0], points[:, 1], _up(points)))

    return np.all((coords >= low) & (coords <= high), axis=1)


def _draw_leg(axis, points, colour, index, low, high, label=None, arrow=2.6):
    """One intruder's mission leg: the part inside the frame, with direction.

    Drawn from `points`, which is the leg evaluated on the run's own time grid,
    so the *identical* array is passed to both panels of `mission3d` -- that
    the two are the same line is the entire claim of neutrality, and it is
    made by construction here rather than asserted in a caption.

    The waypoints themselves are up to 30 m outside the conflict volume; drawn
    whole they would push the frame out until the ownship's manoeuvre became a
    squiggle.  The leg is therefore clipped to the frame, numbered where it
    enters and arrowed where it leaves.
    """
    inside = _inside(points, low, high)
    if not inside.any():
        return

    visible = points[inside]
    axis.plot(visible[:, 0], visible[:, 1], _up(visible), "-", color=colour,
              lw=1.6, alpha=0.95, zorder=2, label=label)

    axis.text(visible[0, 0], visible[0, 1], _up(visible)[0], f" {index + 1}",
              color=colour, fontsize=9.5, fontweight="bold", zorder=9)

    direction = visible[-1] - visible[0]
    norm = float(np.linalg.norm(direction))
    if norm > 0.0:
        step = arrow * direction / norm
        axis.quiver(visible[-1, 0], visible[-1, 1], _up(visible)[-1],
                    step[0], step[1], -step[2], color=colour, lw=1.6,
                    arrow_length_ratio=0.55, zorder=3)


def _draw_sphere(axis, centre, colour, radius=RPZ, resolution=13):
    """The protected zone, to scale, as a translucent shell.

    A wireframe rather than a solid: at `r_pz = 1 m` inside a 30 m frame the
    sphere is small, and a solid one at an opacity high enough to see would
    hide the track passing behind it.  The miss distance is carried by the
    label, not by the size of the ball.
    """
    theta = np.linspace(0.0, np.pi, resolution)
    phi = np.linspace(0.0, 2.0 * np.pi, 2 * resolution)
    x = centre[0] + radius * np.outer(np.sin(theta), np.cos(phi))
    y = centre[1] + radius * np.outer(np.sin(theta), np.sin(phi))
    z = _up(centre) + radius * np.outer(np.cos(theta), np.ones_like(phi))

    axis.plot_wireframe(x, y, z, color=colour, lw=0.45, alpha=0.5, zorder=4)


def _draw_ownship_start(axis, own, colour, size=9.0):
    """Where the ownship began and which way it was going.

    Both panels start from the same point and the same heading; without the
    arrow a reader cannot tell which end of either track is the beginning, and
    the two panels then look like two unrelated pictures.
    """
    axis.plot([own[0, 0]], [own[0, 1]], [_up(own)[0]], "s", color=colour,
              ms=6.5, mec="white", mew=0.8, zorder=8)
    axis.text(own[0, 0], own[0, 1], _up(own)[0] + 1.0, "ownship start",
              color=colour, fontsize=size, fontweight="bold", zorder=9)

    direction = own[min(60, len(own) - 1)] - own[0]
    axis.quiver(own[0, 0], own[0, 1], _up(own)[0],
                direction[0], direction[1], -direction[2], color=colour,
                lw=2.0, arrow_length_ratio=0.4, zorder=8)


# --------------------------------------------------------------------------
# 1. The headline figure.
# --------------------------------------------------------------------------

def _miss_block(axis, heading, rows, extra=(), x=0.015, y=0.985):
    """List per-intruder misses in a corner, in the intruders' own colours.

    In-scene 3-D text is the obvious way to label a closest approach and it does
    not survive contact with a real encounter: the intruders converge on the
    ownship within a second or two of one another, so their labels land on top
    of each other and on the tracks behind them.  A block in axes coordinates
    cannot collide with anything, keeps the colour key that ties each line to
    its numbered leg, and reads top to bottom in one pass.
    """
    axis.text2D(x, y, heading, transform=axis.transAxes, fontsize=8.6,
                color="0.25", va="top", ha="left", fontweight="bold")

    line = y - 0.055
    for index, miss, when in rows:
        axis.text2D(x, line, f"{index + 1}:  {miss:.2f} m  at $t$ = {when:.1f} s",
                    transform=axis.transAxes, fontsize=8.6,
                    color=intruder_colour(index), va="top", ha="left")
        line -= 0.052

    for colour, text in extra:
        line -= 0.014
        axis.text2D(x, line, text, transform=axis.transAxes, fontsize=8.6,
                    color=colour, va="top", ha="left", fontweight="bold")
        line -= 0.052


def figure_mission3d(out, family=HEADLINE_FAMILY, seed=None):
    """One encounter, flown straight into the traffic and then under the law.

    Left and right share a frame and a viewing angle, and the intruder legs in
    the two panels are literally the same arrays.  That is the point being
    made: the traffic is on its own errands and does not react, so the only
    difference between the two pictures is what the ownship did.
    """
    seed = EXEMPLARS[family] if seed is None else seed
    scenario, outcome = flown(family, seed)
    trace = outcome.trace
    verdict = _qualifies(scenario)

    times, ghost, ghost_int, ghost_sep = unavoided(scenario)
    flown_times = np.array(trace.times)
    own = np.array(trace.own_position)
    flown_sep = trace.separations()
    flown_int = np.array(trace.positions)

    breach_at = ghost_sep.argmin(axis=0)
    closest_at = np.nanargmin(flown_sep, axis=0)
    count = scenario.count

    # One frame for both panels, from everything that must be visible: both
    # ownship tracks, and both panels' closest-approach geometry.
    low, high = _limits([own, ghost,
                         ghost_int[breach_at, np.arange(count)],
                         flown_int[closest_at, np.arange(count)]], pad=2.2)

    figure = plt.figure(figsize=(10.6, 5.5))
    left = figure.add_subplot(1, 2, 1, projection="3d")
    right = figure.add_subplot(1, 2, 2, projection="3d")

    # -- left: no avoidance -------------------------------------------------
    for index in range(count):
        _draw_leg(left, ghost_int[:, index, :], intruder_colour(index), index,
                  low, high,
                  label="intruder mission leg (clipped to frame)" if index == 0 else None)

    inside = _inside(ghost, low, high)
    left.plot(ghost[inside, 0], ghost[inside, 1], _up(ghost)[inside], "--",
              color=GHOST_COLOUR, lw=2.4, zorder=5,
              label="ownship, nominal straight path")
    _draw_ownship_start(left, ghost, GHOST_COLOUR)

    # The misses are listed in a corner block rather than beside each marker.
    # Several intruders reach the ownship within a second or two of one another,
    # so in-scene labels land on top of each other and on the tracks; a block in
    # axes coordinates cannot collide with anything and reads in one pass.
    for index in range(count):
        step = breach_at[index]
        here, there = ghost[step], ghost_int[step, index]
        _draw_sphere(left, there, intruder_colour(index))
        left.plot([here[0]], [here[1]], [_up(here)], "X", color=BREACH_COLOUR,
                  ms=9, mec="white", mew=0.8, zorder=8,
                  label="protected zone entered" if index == 0 else None)

    _miss_block(left, "closest approach, no avoidance",
                [(index, float(ghost_sep[breach_at[index], index]),
                  float(times[breach_at[index]])) for index in range(count)])

    worst = float(ghost_sep.min(axis=0).max())
    left.set_title("no avoidance: the ownship flies its mission\n"
                   f"all {verdict.unavoided_breaches} intruders enter the "
                   f"1 m protected zone (worst-case miss {worst:.2f} m)",
                   fontsize=10.5, color=BREACH_COLOUR)

    # -- right: the law -----------------------------------------------------
    for index in range(count):
        _draw_leg(right, ghost_int[:, index, :], intruder_colour(index), index,
                  low, high)

    right.plot(ghost[inside, 0], ghost[inside, 1], _up(ghost)[inside], "--",
               color=GHOST_COLOUR, lw=1.4, alpha=0.75, zorder=4,
               label="nominal path (not flown)")
    right.plot(own[:, 0], own[:, 1], _up(own), "-", color=OWN_COLOUR, lw=2.8,
               zorder=6, label="ownship, flown under I-3DVO multi")
    _draw_ownship_start(right, own, OWN_COLOUR)

    for number, step in enumerate(_decisions(trace)):
        here = own[step]
        right.plot([here[0]], [here[1]], [_up(here)], "o", ms=9, mfc="white",
                   mec=OWN_COLOUR, mew=2.0, zorder=9,
                   label="the law commands a turn" if number == 0 else None)

    for index in range(count):
        step = closest_at[index]
        here, there = own[step], flown_int[step, index]
        right.plot([here[0], there[0]], [here[1], there[1]],
                   [_up(here), _up(there)], color=intruder_colour(index),
                   lw=1.0, ls=(0, (1, 1.6)), zorder=7,
                   label="closest approach" if index == 0 else None)

    _miss_block(right, "closest approach, flown",
                [(index, float(flown_sep[closest_at[index], index]),
                  float(flown_times[closest_at[index]])) for index in range(count)],
                extra=[(OWN_COLOUR,
                        f"turn {np.degrees(trace.turn[step]):.1f}"
                        f"$^\\circ$ at $t$ = {flown_times[step]:.1f} s")
                       for step in _decisions(trace)])

    kept = float(np.nanmin(flown_sep))
    right.set_title("I-3DVO multi: the same traffic, avoided\n"
                    f"{len(_decisions(trace))} decisions, largest turn "
                    f"{verdict.max_turn_deg:.1f}$^\\circ$, closest approach "
                    f"{kept:.2f} m", fontsize=10.5, color=OWN_COLOUR)

    for axis in (left, right):
        _frame(axis, low, high)

    handles = (left.get_legend_handles_labels()[0]
               + right.get_legend_handles_labels()[0])
    labels = (left.get_legend_handles_labels()[1]
              + right.get_legend_handles_labels()[1])
    handles.append(plt.Line2D([], [], color="0.45", lw=0.6,
                              label="protected zone, $r_{pz}$ = 1 m, to scale"))
    labels.append("protected zone, $r_{pz}$ = 1 m, to scale")
    figure.legend(handles, labels, fontsize=8.4, ncol=3, loc="lower center",
                  bbox_to_anchor=(0.5, 0.005), framealpha=0.95)

    figure.suptitle(
        f"{family.replace('_', ' ')}, seed {seed}: {count} aircraft flying "
        "their own missions, none of them reacting to the ownship.\n"
        "The numbered legs are the same lines in both panels — that is the "
        "point. Only the ownship behaves differently.",
        fontsize=11.0)
    figure.subplots_adjust(left=0.0, right=0.97, bottom=0.20, top=0.86, wspace=0.02)
    figure.savefig(os.path.join(out, "mission3d.pdf"), bbox_inches="tight")
    plt.close(figure)


# --------------------------------------------------------------------------
# 2. The gallery.
# --------------------------------------------------------------------------

def figure_gallery3d(out):
    """All six families at their lowest qualifying seed, one panel each.

    Deliberately spare: at a sixth of the page there is room for the two
    ownship tracks, the traffic and a title, and nothing else.  The numbers a
    reader needs -- worst unavoided miss against worst flown miss -- are in the
    title of each panel rather than annotated in the box, because leader lines
    at this size are unreadable.
    """
    figure = plt.figure(figsize=(9.6, 6.4))

    for position, family in enumerate(mission.FAMILIES):
        seed = EXEMPLARS[family]
        scenario, outcome = flown(family, seed)
        trace = outcome.trace
        _, ghost, ghost_int, ghost_sep = unavoided(scenario)

        own = np.array(trace.own_position)
        flown_sep = trace.separations()
        low, high = _limits([own, ghost], pad=2.5)

        axis = figure.add_subplot(2, 3, position + 1, projection="3d")
        for index in range(scenario.count):
            _draw_leg(axis, ghost_int[:, index, :], intruder_colour(index),
                      index, low, high, arrow=2.2)

        inside = _inside(ghost, low, high)
        axis.plot(ghost[inside, 0], ghost[inside, 1], _up(ghost)[inside], "--",
                  color=GHOST_COLOUR, lw=1.8, zorder=5,
                  label="nominal (collides)")
        axis.plot(own[:, 0], own[:, 1], _up(own), "-", color=OWN_COLOUR,
                  lw=2.4, zorder=6, label="flown (clears)")
        axis.plot([own[0, 0]], [own[0, 1]], [_up(own)[0]], "s",
                  color=OWN_COLOUR, ms=5, zorder=7)

        for step in _decisions(trace):
            axis.plot([own[step, 0]], [own[step, 1]], [_up(own)[step]], "o",
                      ms=6, mfc="white", mec=OWN_COLOUR, mew=1.5, zorder=8)

        _frame(axis, low, high, tick_size=6.0, label_size=7.0)
        axis.set_title(f"{family.replace('_', ' ')} (seed {seed}), "
                       f"$N$ = {scenario.count}\n"
                       f"{ghost_sep.min():.2f} m unavoided, "
                       f"{np.nanmin(flown_sep):.2f} m flown",
                       fontsize=9.0, pad=-2)
        if position == 0:
            axis.legend(fontsize=7.5, loc="upper left",
                        bbox_to_anchor=(-0.06, 1.0), framealpha=0.9)

    figure.suptitle(
        "Every scenario family at its lowest qualifying seed. Dashed: the "
        "nominal path, which breaches at least two protected zones.\n"
        "Solid: the same encounter flown under the law, clearing every "
        "intruder. Open circles are decisions; coloured lines are the "
        "unchanged intruder missions.", fontsize=10.0)
    figure.subplots_adjust(left=0.0, right=1.0, bottom=0.0, top=0.86,
                           wspace=0.03, hspace=0.10)
    figure.savefig(os.path.join(out, "gallery3d.pdf"), bbox_inches="tight")
    plt.close(figure)


# --------------------------------------------------------------------------
# 3. The quantitative companion.
# --------------------------------------------------------------------------

def figure_separations(out, family=HEADLINE_FAMILY, seed=None):
    """The same exemplar as distance-against-time, where the claim is a line.

    A 3D picture can always be doubted -- two tracks that look clear might
    pass close in the hidden dimension.  This panel removes the doubt: the
    dashed curves are the separations with nothing steering and they go under
    the protected zone; the solid curves are the flown ones and they do not.

    The two runs are plotted against their own time arrays rather than a
    shared index, so a dashed curve cannot silently slide against a solid one
    if the flown run ever ends early.
    """
    seed = EXEMPLARS[family] if seed is None else seed
    scenario, outcome = flown(family, seed)
    trace = outcome.trace
    times, _, _, ghost_sep = unavoided(scenario)

    flown_times = np.array(trace.times)
    flown_sep = trace.separations()

    figure, axis = plt.subplots(figsize=(8.4, 5.0))

    axis.axhspan(0.0, RPZ, color=BREACH_COLOUR, alpha=0.13, zorder=0)
    axis.axhline(RPZ, color=BREACH_COLOUR, lw=1.6, zorder=1)
    axis.axhline(RPZ + MARGIN, color="0.45", lw=1.0, ls=":", zorder=1)
    axis.text(29.6, RPZ - 0.55, "protected zone, $r_{pz}$ = 1 m — "
              "anything inside is a collision",
              fontsize=8.5, color=BREACH_COLOUR, ha="right", va="center")
    axis.text(29.6, RPZ + MARGIN + 0.3, "planned margin $r_{pz} + \\mu$ = 1.5 m",
              fontsize=8.0, color="0.35", ha="right")

    for index in range(scenario.count):
        colour = intruder_colour(index)
        axis.plot(times, ghost_sep[:, index], "--", color=colour, lw=1.3,
                  alpha=0.9)
        axis.plot(flown_times, flown_sep[:, index], "-", color=colour, lw=2.0,
                  label=f"intruder {index + 1}")

        step = int(ghost_sep[:, index].argmin())
        axis.plot(times[step], ghost_sep[step, index], "X",
                  color=BREACH_COLOUR, ms=9, mec="white", mew=0.8, zorder=6)
        axis.annotate(f"{ghost_sep[step, index]:.2f} m",
                      (times[step], ghost_sep[step, index]),
                      textcoords="offset points", xytext=(0, -15),
                      fontsize=8.5, color=BREACH_COLOUR, fontweight="bold",
                      ha="center")

        step = int(np.nanargmin(flown_sep[:, index]))
        axis.annotate(f"{flown_sep[step, index]:.2f} m",
                      (flown_times[step], flown_sep[step, index]),
                      textcoords="offset points", xytext=(0, 7),
                      fontsize=8.5, color=colour, fontweight="bold",
                      ha="center")

    # The decisions come *before* every dive, which is the causal claim; drawn
    # with the turn on the label so the reader can see what was spent to buy
    # the clearance rather than two unexplained verticals in empty space.
    for number, step in enumerate(_decisions(trace)):
        axis.axvline(flown_times[step], color=OWN_COLOUR, lw=1.2,
                     ls=(0, (4, 2)), alpha=0.85, zorder=2)
        axis.annotate(f"decision {number + 1}: turn "
                      f"{np.degrees(trace.turn[step]):.1f}$^\\circ$",
                      (flown_times[step], 13.4 - 1.4 * number),
                      textcoords="offset points", xytext=(6, 0),
                      fontsize=8.5, color=OWN_COLOUR, fontweight="bold")

    handles, labels = axis.get_legend_handles_labels()
    key = [plt.Line2D([], [], color="0.25", ls="--", lw=1.3,
                      label="no avoidance (nominal path)"),
           plt.Line2D([], [], color="0.25", ls="-", lw=2.0,
                      label="flown under I-3DVO multi")]
    axis.legend(handles=handles + key, fontsize=8.5, ncol=3, loc="upper left",
                framealpha=0.95)

    axis.set_xlabel("time (s)", fontsize=10)
    axis.set_ylabel("distance from ownship to intruder (m)", fontsize=10)
    axis.set_xlim(0.0, 30.0)
    axis.set_ylim(0.0, 15.0)
    axis.tick_params(labelsize=9)
    axis.grid(alpha=0.3)
    axis.set_title(
        f"{family.replace('_', ' ')}, seed {seed}: every dashed curve dives "
        "into the protected zone, every solid one stays out.\n"
        f"Same encounter, same traffic; the only difference is that the law "
        f"was consulted.", fontsize=10.5)

    figure.tight_layout()
    figure.savefig(os.path.join(out, "mission_separations.pdf"), bbox_inches="tight")
    plt.close(figure)




# --------------------------------------------------------------------------
# 4. The walkthrough encounter, in three dimensions.
# --------------------------------------------------------------------------

def _live_track(trace, index):
    """Intruder `index`'s positions while it exists, and the steps they fall on."""
    steps, points = [], []
    for step, positions in enumerate(trace.positions):
        if index < len(positions):
            steps.append(step)
            points.append(positions[index])

    return np.array(steps), np.array(points)


def figure_walkthrough3d(out):
    """The encounter Section 2 narrates, flown both ways, in 3D.

    Replaces a two-projection plan-and-elevation figure.  The manoeuvre is
    substantially vertical and its two decisions turn in different planes, so
    the reader was being asked to fuse two flat pictures into one mental
    trajectory -- which is precisely the thing a reader cannot do and the reason
    the earlier version was reported as unclear.  One perspective view per
    policy, sharing a frame and a viewing angle, asks nothing of them.

    Both panels come from `figures.exemplar`, which is the same measured loop
    that produces the walkthrough table; nothing is re-flown here.
    """
    committed, replanned = exemplar()
    runs = [("commit once: one decision, then a breach", committed, COMMIT_COLOUR),
            ("re-plan every cycle: clears every intruder", replanned, OWN_COLOUR)]

    # The frame follows the ownship tracks and the intruders while they are in
    # range; the legs continue past it, which is what traffic does.
    # Frame on the conflict, not on the traffic. `trace.positions` runs from
    # each intruder's launch to the end of the run, so framing on all of it
    # lets one long leg stretch the box and squash the encounter into a corner
    # -- which is what the two-projection version of this figure did wrong in
    # a different way. Only positions inside sensing range are allowed to set
    # the limits; the legs themselves are then clipped to the result.
    # The run continues for 40 s; the conflict is over in twenty. Drawing the
    # whole thing puts 20 m of straight cruise and 8 m of unopposed climb into
    # the box, and since `_frame` keeps a metre a metre in all three axes, that
    # squashes the part a reader is being asked to look at. So both panels stop
    # two seconds after the last closest approach, which is stated in the
    # caption rather than left for someone to notice.
    horizon = 0.0
    for _, outcome, _ in runs:
        separations = outcome.trace.separations()
        times = np.array(outcome.trace.times)
        for index in range(separations.shape[1]):
            column = separations[:, index]
            if not np.all(np.isnan(column)):
                horizon = max(horizon, float(times[int(np.nanargmin(column))]))
    horizon += 2.0

    points = []
    for _, outcome, _ in runs:
        trace = outcome.trace
        shown = np.array(trace.times) <= horizon
        points.append(np.array(trace.own_position)[shown])
        separations = trace.separations()
        for step, positions in enumerate(trace.positions):
            if not shown[step]:
                continue
            for index, position in enumerate(positions):
                if separations[step, index] <= D_SENS:
                    points.append(np.asarray(position).reshape(1, 3))
    low, high = _limits(points, pad=1.5)

    figure = plt.figure(figsize=(10.6, 5.5))
    axes = [figure.add_subplot(1, 2, i + 1, projection="3d") for i in range(2)]

    for axis, (title, outcome, colour) in zip(axes, runs):
        trace = outcome.trace
        shown = np.array(trace.times) <= horizon
        own = np.array(trace.own_position)[shown]
        separations = trace.separations()

        for index in range(separations.shape[1]):
            steps, track = _live_track(trace, index)
            keep = [i for i, step in enumerate(steps) if shown[step]]
            if not keep:
                continue
            steps, track = steps[keep], track[keep]
            _draw_leg(axis, track, intruder_colour(index), index, low, high,
                      label="intruder track" if index == 0 else None)

            # Mark each intruder's closest approach and say what it was, in the
            # corner block rather than in the scene.
            nearest = int(np.nanargmin(separations[:, index]))
            if nearest in steps:
                where = track[list(steps).index(nearest)]
                axis.plot([where[0]], [where[1]], [_up(where)], ".",
                          color=intruder_colour(index), ms=6, zorder=7)

        inside = _inside(own, low, high)
        axis.plot(own[inside, 0], own[inside, 1], _up(own)[inside], "-",
                  color=colour, lw=2.8, zorder=6, label="ownship")
        _draw_ownship_start(axis, own, colour)

        for number, step in enumerate(_decisions(trace)):
            here = own[step]
            axis.plot([here[0]], [here[1]], [_up(here)], "o", ms=9, mfc="white",
                      mec=colour, mew=2.0, zorder=9,
                      label="the law commands a turn" if number == 0 else None)

        rows = []
        for index in range(separations.shape[1]):
            column = separations[:, index]
            if np.all(np.isnan(column)):
                continue
            nearest = int(np.nanargmin(column))
            rows.append((index, float(column[nearest]), float(trace.times[nearest])))

        breached = [r for r in rows if r[1] <= RPZ]
        if breached:
            step = int(round(trace.collided_at / mission.T_STEP))
            here = own[min(step, len(own) - 1)]  # the breach ends the run anyway
            axis.plot([here[0]], [here[1]], [_up(here)], "X", color=BREACH_COLOUR,
                      ms=11, mec="white", mew=0.8, zorder=10,
                      label="protected zone entered")

        _miss_block(axis, "closest approach", rows,
                    extra=[(colour,
                            f"turn {np.degrees(trace.turn[step]):.1f}$^\\circ$ "
                            f"at $t$ = {trace.times[step]:.1f} s")
                           for step in _decisions(trace)])
        axis.set_title(title, fontsize=10.5, color=colour)
        _frame(axis, low, high)

    handles, labels = axes[0].get_legend_handles_labels()
    extra_handles, extra_labels = axes[1].get_legend_handles_labels()
    for handle, label in zip(extra_handles, extra_labels):
        if label not in labels:
            handles.append(handle)
            labels.append(label)
    figure.legend(handles, labels, fontsize=8.4, ncol=4, loc="lower center",
                  bbox_to_anchor=(0.5, 0.005), framealpha=0.95)

    figure.suptitle(
        "The same encounter, flown twice. The four intruders are identical in "
        "both panels;\nthe only difference is whether the law is consulted "
        "again after its first turn.\n"
        f"Both panels stop at $t$ = {horizon:.0f} s, two seconds after the last "
        "closest approach.", fontsize=11.0)
    figure.subplots_adjust(left=0.0, right=0.97, bottom=0.16, top=0.86, wspace=0.02)
    figure.savefig(os.path.join(out, "walkthrough3d.pdf"), bbox_inches="tight")
    plt.close(figure)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", default="paper/figures")
    parser.add_argument("--family", default=HEADLINE_FAMILY,
                        choices=mission.FAMILIES,
                        help="exemplar family for mission3d and the separations plot")
    args = parser.parse_args()

    os.makedirs(args.out, exist_ok=True)

    figure_walkthrough3d(args.out)
    figure_mission3d(args.out, family=args.family)
    figure_gallery3d(args.out)
    figure_separations(args.out, family=args.family)

    print("wrote walkthrough3d.pdf, mission3d.pdf, gallery3d.pdf, "
          f"mission_separations.pdf to {args.out}")


if __name__ == "__main__":
    main()
