"""Figures for the preprint.

    python3 -m paper.figure_data --runs 200      # once, ~6 min
    python3 -m paper.make_figures

Every number plotted comes from `paper/figures/run_data.json`,
`results/chapter2/settling_table.json` or a live call into the law itself --
nothing here is drawn by hand or re-typed.
"""

import json

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Arc, Circle, Polygon

from i3dvo.avoidance import conic_curve
from i3dvo.velocity_obstacle import Params, cone
from sim.experiment_direction import cached_table
from sim.experiment_projected import sample_population, settle_seconds
from sim.scenario import sample_encounter
from sim.velocity_obstacle import METHOD_OPTIMAL, escape_velocity_ch2

# Categorical hues in fixed order, validated for CVD separation against the
# figure surface (Okabe-Ito subset; adjacent-pair dE 11.0 deutan, 25.8 normal).
ARM_COLOR = {"eq232": "#D55E00",
             "projected_floor": "#0072B2",
             "always90": "#009E73"}
ARM_LABEL = {"eq232": "Eq. (2.32)",
             "projected_floor": "forward projection",
             "always90": r"always $90^\circ$"}
ARMS = ("eq232", "projected_floor", "always90")

INK = "#1a1a1a"
MUTED = "#6b6b6b"
FAINT = "#d8d8d8"

V_OWN = np.array([1.0, 0.0, 0.0])
X_OWN0 = np.array([-10.0, 0.0, 0.0])
RPZ = 1.0

plt.rcParams.update({
    "font.family": "serif",
    "font.serif": ["DejaVu Serif"],
    "mathtext.fontset": "dejavuserif",
    "font.size": 8.5,
    "axes.labelsize": 8.5,
    "axes.titlesize": 9,
    "axes.edgecolor": MUTED,
    "axes.labelcolor": INK,
    "axes.spines.top": False,
    "axes.spines.right": False,
    "xtick.color": MUTED,
    "ytick.color": MUTED,
    "xtick.labelsize": 8,
    "ytick.labelsize": 8,
    "legend.frameon": False,
    "legend.fontsize": 8,
    "grid.color": FAINT,
    "grid.linewidth": 0.6,
    "figure.dpi": 200,
    "savefig.bbox": "tight",
})


def detection_state(scenario, d_sens):
    """Positions the instant the separation first falls inside `d_sens`.

    Both vehicles reach the origin at t = 10 s, so the separation shrinks
    linearly and the detection instant is exact. `results/chapter2/budget_proxy.py`.
    """
    d0 = scenario.x_int - X_OWN0
    v_rel = scenario.v_int - V_OWN
    t_det = 10.0 * (1.0 - d_sens * (1.0 - 1e-9) / np.linalg.norm(d0))
    return (X_OWN0 + V_OWN * t_det,
            scenario.x_int + scenario.v_int * t_det,
            (d_sens - RPZ) / np.linalg.norm(v_rel))


def load_runs():
    with open("paper/figures/run_data.json") as source:
        return json.load(source)


def cell(data, arm, d_sens):
    return next(c for c in data["cells"]
                if c["arm"] == arm and c["d_sens"] == d_sens)


# --------------------------------------------------------------------------
# Figure 1: what the law solves
# --------------------------------------------------------------------------

def figure_geometry(scenario, d_sens, path):
    x_own, x_int, _ = detection_state(scenario, d_sens)
    params = Params(rpz=RPZ, n_vertices=200, d_sens=d_sens)
    c = cone(x_own, x_int, params)
    solution = escape_velocity_ch2(x_own, V_OWN, x_int, scenario.v_int,
                                   params, METHOD_OPTIMAL)

    fig, (ax, bx) = plt.subplots(1, 2, figsize=(7.0, 3.0))

    # (a) position space: the collision cone, drawn in the plane of d_oi.
    d = c.d_oi
    alpha = c.alpha_vo
    reach = d * 1.25
    ax.add_patch(Polygon([[0, 0],
                          [reach, reach * np.tan(alpha)],
                          [reach, -reach * np.tan(alpha)]],
                         closed=True, facecolor="#D55E00", alpha=0.10,
                         edgecolor="none"))
    for sign in (1, -1):
        ax.plot([0, reach], [0, sign * reach * np.tan(alpha)],
                color="#D55E00", lw=1.0)
    ax.add_patch(Circle((d, 0), RPZ, facecolor="#D55E00", alpha=0.22,
                        edgecolor="#D55E00", lw=1.0))
    ax.plot([0, d], [0, 0], color=MUTED, lw=0.8, ls=(0, (4, 3)))
    ax.plot(0, 0, "o", color=INK, ms=5)
    ax.plot(d, 0, "o", color="#D55E00", ms=4)
    ax.add_patch(Arc((0, 0), 7.0, 7.0, theta1=0,
                     theta2=np.degrees(alpha), color=INK, lw=0.8))
    ax.annotate(r"$\alpha_{vo}$", (3.7, 0.62), color=INK,
                arrowprops=dict(arrowstyle="-", color=INK, lw=0.6),
                xytext=(3.1, 1.35))
    ax.annotate(r"$d_{oi}$", (0.62 * d, -0.62), color=MUTED, ha="center")
    ax.annotate(r"$r_{pz}$", (d + 0.35, 1.05), color="#D55E00")
    ax.annotate("ownship", (-0.35, -1.15), color=INK)
    ax.annotate("intruder", (d - 1.4, 1.55), color="#D55E00")
    ax.set_xlim(-1.4, reach + 0.6)
    ax.set_ylim(-2.0, 2.3)
    ax.set_aspect("equal")
    ax.set_title(r"(a) the collision cone", loc="left", color=INK)
    ax.set_xticks([])
    ax.set_yticks([])
    for side in ("left", "bottom"):
        ax.spines[side].set_visible(False)

    # (b) velocity space, inside the chosen avoidance plane.
    phi = solution.phi
    speed = np.linalg.norm(V_OWN)
    beta, vx, vy = conic_curve(c, phi, scenario.v_int, 400, hyperbolic=False)
    keep = np.isfinite(vx) & np.isfinite(vy)
    bx.fill(vx[keep], vy[keep], facecolor="#D55E00", alpha=0.18, lw=0)
    bx.plot(vx[keep], vy[keep], color="#D55E00", lw=1.2,
            label="velocity obstacle")
    th = np.linspace(-np.pi, np.pi, 400)
    bx.plot(speed * np.cos(th), speed * np.sin(th), color=MUTED, lw=0.9,
            ls=(0, (4, 3)), label=r"constant speed $\|v_o\|$")

    turn = solution.turn_angle
    geometric = 2 * turn - np.sign(turn) * np.pi / 2   # invert Eq. (2.32)
    for angle, colour, label in (
            (geometric, INK, "cone minimum"),
            (turn, "#D55E00", r"Eq. (2.32): $(|\varphi|+\pi/2)/2$")):
        bx.plot([0, speed * np.cos(angle)], [0, speed * np.sin(angle)],
                color=colour, lw=1.4, label=label)
        bx.plot(speed * np.cos(angle), speed * np.sin(angle), "o",
                color=colour, ms=4.5)
    bx.plot([0, speed], [0, 0], color=MUTED, lw=1.0)
    bx.annotate(r"$\mathbf{v}_o$", (speed * 0.5, 0.07), color=MUTED)
    bx.set_xlabel(r"$v_{x^\phi}$  [m/s]")
    bx.set_ylabel(r"$v_{y^\phi}$  [m/s]")
    bx.set_xlim(-0.45, 2.15)
    bx.set_ylim(-1.35, 1.35)
    bx.set_aspect("equal")
    bx.grid(True, lw=0.5)
    bx.set_axisbelow(True)
    bx.set_title(r"(b) the escape, inside the safe plane $\phi$", loc="left",
                 color=INK)
    bx.legend(loc="upper center", bbox_to_anchor=(0.5, -0.28), ncol=2,
              handlelength=1.4, columnspacing=1.2)

    fig.savefig(path)
    plt.close(fig)
    return c, solution


# --------------------------------------------------------------------------
# Figure 2: the budget the constant ignores
# --------------------------------------------------------------------------

def figure_budget(grid, path, n=200):
    cells = (10.0, 6.0, 4.0, 3.0, 2.0)
    budget, settle = {}, {}
    for d_sens in cells:
        rng = np.random.default_rng(20260727)
        params = Params(rpz=RPZ, n_vertices=100, d_sens=d_sens)
        b, s = [], []
        for _ in range(n):
            scenario = sample_encounter(rng)
            x_own, x_int, t_budget = detection_state(scenario, d_sens)
            solution = escape_velocity_ch2(x_own, V_OWN, x_int, scenario.v_int,
                                           params, METHOD_OPTIMAL)
            if not solution.engaged or solution.degenerate:
                continue
            if not np.all(np.isfinite(solution.v_target)):
                continue
            b.append(t_budget)
            s.append(settle_seconds(grid, solution.turn_angle, solution.phi))
        budget[d_sens], settle[d_sens] = np.array(b), np.array(s)

    fig, (ax, bx) = plt.subplots(1, 2, figsize=(7.0, 2.9),
                                 gridspec_kw={"width_ratios": [1.25, 1]})
    x = np.arange(len(cells))
    for series, colour, label in (
            (budget, "#0072B2", "time available to closest approach"),
            (settle, "#D55E00", "time to settle on the commanded escape")):
        med = [np.median(series[d]) for d in cells]
        lo = [np.percentile(series[d], 10) for d in cells]
        hi = [np.percentile(series[d], 90) for d in cells]
        ax.fill_between(x, lo, hi, color=colour, alpha=0.16, lw=0)
        ax.plot(x, med, color=colour, lw=1.8, marker="o", ms=4, label=label)
    ax.set_xticks(x)
    ax.set_xticklabels([f"{d:g}" for d in cells])
    ax.set_xlabel(r"$d_{\mathrm{sens}}$  [m]")
    ax.set_ylabel("seconds")
    ax.set_yscale("log")
    ax.set_yticks([0.4, 0.6, 1.0, 2.0, 4.0])
    ax.set_yticklabels(["0.4", "0.6", "1", "2", "4"])
    ax.minorticks_off()
    ax.grid(True, axis="y", lw=0.5)
    ax.set_axisbelow(True)
    ax.legend(loc="upper right", handlelength=1.4)
    ax.set_title("(a) the two clocks cross between 6 and 4 m", loc="left",
                 color=INK)

    late = [100.0 * np.mean(settle[d] > budget[d]) for d in cells]
    bars = bx.bar(x, late, color="#D55E00", width=0.62)
    for rect, value in zip(bars, late):
        bx.annotate(f"{value:.0f}%", (rect.get_x() + rect.get_width() / 2,
                                      value + 2.5),
                    ha="center", color=INK, fontsize=8)
    bx.set_xticks(x)
    bx.set_xticklabels([f"{d:g}" for d in cells])
    bx.set_xlabel(r"$d_{\mathrm{sens}}$  [m]")
    bx.set_ylabel("encounters, %")
    bx.set_ylim(0, 112)
    bx.grid(True, axis="y", lw=0.5)
    bx.set_axisbelow(True)
    bx.set_title("(b) escape not reached in time", loc="left", color=INK)

    fig.savefig(path)
    plt.close(fig)
    return {d: (float(np.median(budget[d])), float(np.median(settle[d])),
                float(np.mean(settle[d] > budget[d]))) for d in cells}


# --------------------------------------------------------------------------
# Figure 3: the precomputed table
# --------------------------------------------------------------------------

def figure_settling(grid, path):
    with open("results/chapter2/settling_table.json") as source:
        key = json.load(source)["key"]
    turns, clocks = np.array(key["turns"]), np.array(key["clocks"])

    fig, (ax, bx) = plt.subplots(1, 2, figsize=(7.0, 2.9),
                                 gridspec_kw={"width_ratios": [1.35, 1]})
    mesh = ax.pcolormesh(clocks, turns, grid, cmap="Blues", shading="nearest",
                         vmin=0, vmax=grid.max())
    bar = fig.colorbar(mesh, ax=ax, pad=0.02)
    bar.set_label(r"$t_{\mathrm{settle}}$  [s]")
    bar.outline.set_edgecolor(FAINT)
    ax.set_xlabel(r"plane angle $\phi$  [deg]")
    ax.set_ylabel("commanded turn  [deg]")
    ax.set_xticks([-90, -45, 0, 45, 90])
    ax.set_title(r"(a) $t_{\mathrm{settle}}(\varphi,\phi)$, measured once", loc="left",
                 color=INK)

    for clock, colour, label in ((0, "#D55E00", r"horizontal, $\phi=0^\circ$"),
                                 (90, "#0072B2", r"vertical, $\phi=90^\circ$")):
        column = grid[:, list(clocks).index(clock)]
        bx.plot(turns, column, color=colour, lw=1.8, marker="o", ms=3,
                label=label)
    bx.axvspan(45, 90, color=FAINT, alpha=0.55, lw=0)
    bx.annotate("where the law\nactually commands", (67, 0.35), ha="center",
                color=MUTED, fontsize=7.5)
    bx.set_xlabel("commanded turn  [deg]")
    bx.set_ylabel(r"$t_{\mathrm{settle}}$  [s]")
    bx.grid(True, lw=0.5)
    bx.set_axisbelow(True)
    bx.legend(loc="upper left", handlelength=1.4)
    bx.set_title("(b) the axes are not alike", loc="left", color=INK)

    fig.savefig(path)
    plt.close(fig)


# --------------------------------------------------------------------------
# Figure 4: the fixed point
# --------------------------------------------------------------------------

def figure_fixed_point(scenario, d_sens, grid, path):
    x_own, x_int, t_budget = detection_state(scenario, d_sens)
    params = Params(rpz=RPZ, n_vertices=100, d_sens=d_sens)
    base = escape_velocity_ch2(x_own, V_OWN, x_int, scenario.v_int, params,
                               METHOD_OPTIMAL)
    phi = base.phi

    def demand_after(turn_deg):
        """The turn the cone asks for once the encounter is advanced by the
        settling time of a `turn_deg` command -- the map the method iterates."""
        t_s = settle_seconds(grid, np.radians(turn_deg), phi)
        if t_s >= t_budget:
            return 90.0, t_s
        advanced = escape_velocity_ch2(x_own + V_OWN * t_s, V_OWN,
                                       x_int + scenario.v_int * t_s,
                                       scenario.v_int, params, METHOD_OPTIMAL)
        if not advanced.engaged:
            return turn_deg, t_s
        raw = 2 * abs(advanced.turn_angle) - np.pi / 2
        return float(np.degrees(max(raw, 0.0))), t_s

    candidates = np.linspace(5, 90, 60)
    mapped = np.array([demand_after(t)[0] for t in candidates])

    fig, (ax, bx) = plt.subplots(1, 2, figsize=(7.0, 2.9))

    ax.plot(candidates, mapped, color="#0072B2", lw=1.8,
            label="what the cone demands, one projection later")
    ax.plot(candidates, candidates, color=MUTED, lw=1.0, ls=(0, (4, 3)),
            label="identity: the turn already commanded")

    # The iteration itself, drawn as a cobweb from the law's own command.
    turn = np.degrees(abs(base.turn_angle))
    ax.plot([turn, turn], [0, turn], color=FAINT, lw=0.8)
    for _ in range(4):
        nxt = max(turn, demand_after(turn)[0])
        ax.plot([turn, turn], [turn, nxt], color=INK, lw=1.1)
        ax.plot([turn, nxt], [nxt, nxt], color=INK, lw=1.1)
        if nxt - turn < 0.5:
            turn = nxt
            break
        turn = nxt
    ax.plot(turn, turn, "o", color=INK, ms=6, zorder=5)
    ax.annotate("fixed point", (turn, turn), xytext=(turn - 36, turn + 9),
                color=INK, fontsize=8,
                arrowprops=dict(arrowstyle="-", color=INK, lw=0.7))
    ax.annotate("Eq. (2.32) starts here",
                (np.degrees(abs(base.turn_angle)), 5), ha="right",
                color=MUTED, fontsize=7.5)
    ax.set_xlim(5, 92)
    ax.set_ylim(0, 108)
    ax.set_xlabel("turn considered  [deg]")
    ax.set_ylabel("turn demanded  [deg]")
    ax.grid(True, lw=0.5)
    ax.set_axisbelow(True)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.30), ncol=1,
              handlelength=1.4)
    ax.set_title("(a) the iteration, drawn as a cobweb", loc="left", color=INK)

    horizon = np.linspace(0.0, min(t_budget, 3.0), 160)
    alphas = [np.degrees(cone(x_own + V_OWN * t, x_int + scenario.v_int * t,
                              params).alpha_vo) for t in horizon]
    bx.plot(horizon, alphas, color="#0072B2", lw=1.8)
    bx.fill_between(horizon, 0, alphas, color="#0072B2", alpha=0.12, lw=0)
    settle_here = settle_seconds(grid, base.turn_angle, phi)
    bx.axvline(min(settle_here, horizon[-1]), color=INK, lw=1.0, ls=(0, (4, 3)))
    bx.annotate(r"$t_{\mathrm{settle}}$ of the first command",
                (min(settle_here, horizon[-1]) - 0.05, 8), rotation=90,
                ha="right", color=INK, fontsize=7.5)
    bx.set_xlim(0, horizon[-1])
    bx.set_ylim(0, max(alphas) * 1.15)
    bx.set_xlabel("projection horizon  [s]")
    bx.set_ylabel(r"$\alpha_{vo}$  [deg]")
    bx.grid(True, lw=0.5)
    bx.set_axisbelow(True)
    bx.set_title(r"(b) why: closing widens the cone", loc="left", color=INK)

    fig.savefig(path)
    plt.close(fig)


# --------------------------------------------------------------------------
# Figure 5: the measured outcome
# --------------------------------------------------------------------------

def figure_results(data, path):
    cells = (10.0, 6.0, 4.0, 3.0)
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(7.0, 3.0),
                                 gridspec_kw={"width_ratios": [1, 1.35]})

    width = 0.26
    x = np.arange(len(cells))
    for k, arm in enumerate(ARMS):
        counts = [sum(cell(data, arm, d)["collided"]) for d in cells]
        bars = ax.bar(x + (k - 1) * width, counts, width * 0.88,
                      color=ARM_COLOR[arm], label=ARM_LABEL[arm])
        for rect, value in zip(bars, counts):
            if value == 0:
                continue
            ax.annotate(f"{value}", (rect.get_x() + rect.get_width() / 2,
                                     value + 0.6),
                        ha="center", color=INK, fontsize=7.5)
    ax.annotate("no bar = no collision", (0.30, 0.55), xycoords="axes fraction",
                color=MUTED, fontsize=7.5)
    ax.set_xticks(x)
    ax.set_xticklabels([f"{d:g}" for d in cells])
    ax.set_xlabel(r"$d_{\mathrm{sens}}$  [m]")
    ax.set_ylabel("collisions per 200 encounters")
    ax.set_ylim(0, 32)
    ax.grid(True, axis="y", lw=0.5)
    ax.set_axisbelow(True)
    ax.legend(loc="upper left", handlelength=1.2)
    ax.set_title("(a) collisions", loc="left", color=INK)

    rng = np.random.default_rng(7)
    for j, d_sens in enumerate(cells):
        for k, arm in enumerate(ARMS):
            turns = np.array(cell(data, arm, d_sens)["turns_deg"])
            centre = j + (k - 1) * 0.27
            jitter = centre + rng.uniform(-0.075, 0.075, turns.size)
            bx.plot(jitter, turns, ".", color=ARM_COLOR[arm], ms=1.3,
                    alpha=0.35, rasterized=True)
            bx.plot([centre - 0.10, centre + 0.10],
                    [np.median(turns)] * 2, color=ARM_COLOR[arm], lw=2.2,
                    solid_capstyle="butt")
            if arm == "projected_floor":
                saturated = 100.0 * np.mean(turns >= 89.99)
                bx.annotate(f"{saturated:.0f}%", (centre, 95.5), ha="center",
                            color=ARM_COLOR[arm], fontsize=7.5)
    bx.axhline(90, color=MUTED, lw=0.8, ls=(0, (4, 3)))
    bx.annotate(r"saturated at $\pi/2$", (-0.42, 86.2), ha="left", color=MUTED,
                fontsize=7.5)
    bx.set_xticks(np.arange(len(cells)))
    bx.set_xticklabels([f"{d:g}" for d in cells])
    bx.set_xlabel(r"$d_{\mathrm{sens}}$  [m]")
    bx.set_ylabel("commanded turn  [deg]")
    bx.set_ylim(20, 101)
    bx.grid(True, axis="y", lw=0.5)
    bx.set_axisbelow(True)
    bx.set_title("(b) what each rule spends; bars are medians, % saturated",
                 loc="left", color=INK)

    fig.savefig(path)
    plt.close(fig)


def figure_separation(data, path):
    fig, ax = plt.subplots(figsize=(3.5, 2.7))
    for arm in ARMS:
        row = cell(data, arm, 3.0)
        survivors = np.array([s for s, hit in zip(row["min_sep"], row["collided"])
                              if not hit])
        ordered = np.sort(survivors)
        ax.plot(ordered, np.arange(1, ordered.size + 1) / ordered.size * 100,
                color=ARM_COLOR[arm], lw=1.7, label=ARM_LABEL[arm])
    ax.axvline(RPZ, color=INK, lw=1.0)
    ax.annotate(r"$r_{pz}$", (RPZ + 0.04, 82), color=INK, fontsize=8)
    ax.set_xlim(0.9, 3.2)
    ax.set_xlabel("minimum separation achieved  [m]")
    ax.set_ylabel("survivors, cumulative %")
    ax.grid(True, lw=0.5)
    ax.set_axisbelow(True)
    ax.legend(loc="lower right", handlelength=1.4)
    ax.set_title(r"$d_{\mathrm{sens}} = 3$ m", loc="left", color=INK)
    fig.savefig(path)
    plt.close(fig)


# --------------------------------------------------------------------------
# Figure 6: one encounter
# --------------------------------------------------------------------------

def figure_example(data, path):
    examples = data["examples"]
    if not examples:
        return None
    d_sens = examples[0]["d_sens"]
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(7.0, 2.9))

    longest = max(examples, key=lambda r: len(r["t"]))
    intruder = np.array(longest["x_int"])
    t = np.array(longest["t"])
    ax.plot(intruder[:, 0], intruder[:, 1], color=MUTED, lw=1.2,
            ls=(0, (4, 3)), label="intruder")
    ax.plot(intruder[0, 0], intruder[0, 1], "s", color=MUTED, ms=4)
    for record in examples:
        own = np.array(record["x_own"])
        wide = record["arm"] == "always90"
        ax.plot(own[:, 0], own[:, 1], color=ARM_COLOR[record["arm"]],
                lw=3.6 if wide else 1.4, alpha=0.5 if wide else 1.0,
                zorder=1 if wide else 3, label=ARM_LABEL[record["arm"]])
    ax.plot(-10, 0, "o", color=INK, ms=4)
    ax.set_xlabel("north  [m]")
    ax.set_ylabel("east  [m]")
    ax.grid(True, lw=0.5)
    ax.set_axisbelow(True)
    ax.legend(loc="best", handlelength=1.4)
    ax.set_title(f"(a) ground track, $d_{{\\mathrm{{sens}}}} = {d_sens:g}$ m",
                 loc="left", color=INK)

    for record in examples:
        own = np.array(record["x_own"])
        separation = np.linalg.norm(np.array(record["x_int"]) - own, axis=1)
        wide = record["arm"] == "always90"
        bx.plot(np.array(record["t"]), separation,
                color=ARM_COLOR[record["arm"]],
                lw=3.6 if wide else 1.4, alpha=0.5 if wide else 1.0,
                zorder=1 if wide else 3,
                label=f"{ARM_LABEL[record['arm']]}: {record['min_sep']:.2f} m")
    bx.axhline(RPZ, color=INK, lw=1.0)
    bx.annotate(r"$r_{pz}$", (t[-1] * 0.94, RPZ + 0.25), color=INK, fontsize=8)
    bx.set_xlim(4, min(t[-1], 12))
    bx.set_ylim(0, 9)
    bx.set_xlabel("time  [s]")
    bx.set_ylabel("separation  [m]")
    bx.grid(True, lw=0.5)
    bx.set_axisbelow(True)
    bx.legend(loc="upper right", handlelength=1.4)
    bx.set_title("(b) separation; Eq. (2.32) breaches, the projection does not",
                 loc="left", color=INK)

    fig.savefig(path)
    plt.close(fig)
    return d_sens


def main():
    grid, _ = cached_table()
    data = load_runs()

    rng = np.random.default_rng(20260727)
    scenarios = [sample_encounter(rng) for _ in range(3)]

    figure_geometry(scenarios[0], 10.0, "paper/figures/proj_geometry.pdf")
    stats = figure_budget(grid, "paper/figures/proj_budget.pdf")
    figure_settling(grid, "paper/figures/proj_settling.pdf")
    # An encounter whose fixed point is interior, so the staircase is visible;
    # 59.5 % of this cell saturates instead and the cobweb would be one step.
    figure_fixed_point(sample_population(200, 4.0)[33], 4.0, grid,
                       "paper/figures/proj_fixedpoint.pdf")
    figure_results(data, "paper/figures/proj_results.pdf")
    figure_separation(data, "paper/figures/proj_separation.pdf")
    example_cell = figure_example(data, "paper/figures/proj_example.pdf")

    print("budget medians (t_budget, t_settle, late fraction):")
    for d_sens, row in stats.items():
        print(f"  {d_sens:5.1f} m  {row[0]:6.2f}  {row[1]:6.2f}  {row[2]:6.1%}")
    print(f"example encounter cell: {example_cell}")
    print("figures written to paper/figures/proj_*.pdf")


if __name__ == "__main__":
    main()
