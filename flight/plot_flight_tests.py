"""Regenerate the Chapter 3 flight-test figures from the 2021 logs.

    python3 -m flight.plot_flight_tests [--logs DIR] [--out DIR]

Produces the counterparts of Figures 3.8-3.14 plus same-style panels for the
twelve test cases the thesis shows no figure for, and a chart of the Table 3.4
audit. Everything is drawn from the campaign's own 21-column traces, the
`Results` triple and the 400-sample `VO` curve -- nothing is re-flown and
nothing is recomputed by the port, so these are the thesis's own data replotted.

Which thesis figures can and cannot be regenerated:

- **3.8-3.11** (16a/16b) and **3.12-3.14** (23a/b/c): yes, all the data survives.
- **3.6/3.7** (5a/5b): **no.** Tests 1-7 were flown 2021-08-12 and that day's
  folders hold only PX4 `.ulg` files -- the text logger was written mid-campaign.
- **3.10** is a lat/lon plot on a satellite basemap. The traces carry local NED
  only, so the regenerated version is north-east in metres. Same trajectory,
  no basemap, and no claim to be the same picture.

The velocity-obstacle panels plot the logged `VO` file directly rather than a
recomputation. That is deliberate: `tests/test_golden_flight.py` already
establishes that the port reproduces those 400 samples to 1e-9, so redrawing
them from the port would prove nothing the tests do not already assert, and
would quietly turn a data plot into a model plot.
"""

import argparse
import os

import matplotlib

matplotlib.use("Agg")           # never try to open a window

import matplotlib.pyplot as plt     # noqa: E402
import numpy as np                  # noqa: E402

from flight.audit_table_3_4 import DEFAULT_LOGS, load                 # noqa: E402
from flight.table_3_4 import (DIRECTORY, PRINTED, SIM_DIRECTORY,      # noqa: E402
                              SIM_ROOT, scenario_seconds)

T, OWN_POS, OWN_VEL, INT_POS, D_OI, RPZ, V_TARGET = (
    0, slice(1, 4), slice(4, 7), slice(10, 13), 16, 17, slice(18, 21))

PRINTED_BY_CASE = {row[0]: row for row in PRINTED}


def results_and_vo(logs_root, directory):
    """The logged `[turn_upper, turn_lower, phi]` and 400-sample VO curve."""
    path = os.path.join(logs_root, directory)
    if not os.path.isdir(path):
        return None, None

    names = os.listdir(path)
    results = [f for f in names if f.startswith("Results")]
    curve = [f for f in names if f.startswith("VO")]

    return (np.loadtxt(os.path.join(path, results[0])) if results else None,
            np.loadtxt(os.path.join(path, curve[0])) if curve else None)


def velocity_response(cases, logs_root, out, number, sim=None):
    """Figures 3.8 / 3.12: flown velocity solid, commanded target dashed."""
    figure, axes = plt.subplots(3, 1, figsize=(7.5, 6.0), sharex=True)
    window = scenario_seconds(cases[0])
    series = [(c, load(logs_root, DIRECTORY[c]), None) for c in cases]
    if sim is not None:
        series.append(("Sim (Gazebo)", load(SIM_ROOT, sim), "--"))

    for index, (label, trace, _) in enumerate(series):
        if trace is None:
            continue
        inside = trace[:, T] <= window
        colour = f"C{index}"
        for axis, component in zip(axes, range(3)):
            axis.plot(trace[inside, T], trace[inside, OWN_VEL][:, component],
                      color=colour, lw=1.4, label=label)
            axis.plot(trace[inside, T], trace[inside, V_TARGET][:, component],
                      color=colour, lw=1.1, ls="--", label=f"Des {label}")

    for axis, name in zip(axes, ("$v_x$", "$v_y$", "$v_z$")):
        axis.set_ylabel(f"{name} (m/s)")
        axis.grid(alpha=0.3)
    axes[-1].set_xlabel("t (s)")
    axes[0].legend(ncol=3, fontsize=7, loc="lower left")
    axes[0].set_title(f"Figure {number} regenerated: velocity response, "
                      f"tests {', '.join(cases)}", fontsize=10)
    figure.tight_layout()
    figure.savefig(os.path.join(out, f"fig_{number.replace('.', '_')}_velocity.png"), dpi=150)
    plt.close(figure)


def separation(cases, logs_root, out, number, sim=None):
    """Figures 3.9 / 3.13: `d_oi` against time, with the protected radius."""
    figure, axis = plt.subplots(figsize=(7.0, 4.0))
    window = scenario_seconds(cases[0])
    series = [(c, load(logs_root, DIRECTORY[c])) for c in cases]
    if sim is not None:
        series.append(("Sim (Gazebo)", load(SIM_ROOT, sim)))

    for index, (label, trace) in enumerate(series):
        if trace is None:
            continue
        inside = trace[:, T] <= window
        floor = trace[inside, D_OI].min()
        axis.plot(trace[inside, T], trace[inside, D_OI], color=f"C{index}",
                  lw=1.5, label=f"{label}  ($d_{{min}}$ = {floor:.2f} m)")

    axis.axhline(1.0, color="k", lw=1.2, label="$r_{pz}$ = 1 m")
    axis.set_xlabel("t (s)")
    axis.set_ylabel("$d_{oi}$ (m)")
    axis.set_ylim(0, 15)
    axis.set_xlim(0, window)
    axis.grid(alpha=0.3)
    axis.legend(fontsize=8)
    axis.set_title(f"Figure {number} regenerated: ownship-intruder separation, "
                   f"tests {', '.join(cases)}", fontsize=10)
    figure.tight_layout()
    figure.savefig(os.path.join(out, f"fig_{number.replace('.', '_')}_separation.png"), dpi=150)
    plt.close(figure)


def velocity_obstacle(cases, logs_root, out, number):
    """Figures 3.11 / 3.14: the conic and the turn circle in the safe plane.

    The logged curve is `hstack((xcircle, ycircle, vx, vy))`, 100 samples each:
    the turn circle of radius `|v_o|` and the conic section the plane cuts from
    the collision cone. The black arrow is the initial velocity, which in plane
    coordinates lies along `x_phi`; the coloured arrow is the flown escape.

    The dashed arrows are Eq (2.32)'s two inputs, recovered exactly rather than
    guessed: `ellipse_turns` stores `turn_lower = (raw - pi/2) / 2`, so the raw
    minimum turn is `2 * turn_lower + pi/2` and the other input is `-pi/2`.
    """
    figure, axis = plt.subplots(figsize=(6.4, 5.2))

    for index, case in enumerate(cases):
        diagnostics, curve = results_and_vo(logs_root, DIRECTORY[case])
        if curve is None or diagnostics is None:
            continue

        xcircle, ycircle = curve[:100], curve[100:200]
        vx, vy = curve[200:300], curve[300:400]
        speed = float(np.hypot(xcircle, ycircle).mean())
        turn = float(diagnostics[1])            # turn_lower is what flew (D2)

        if index == 0:
            axis.plot(xcircle, ycircle, "k-", lw=1.4, label="turn circle")
            axis.arrow(0, 0, speed, 0, color="k", lw=1.4,
                       head_width=0.05 * speed, length_includes_head=True)

        axis.plot(vx, vy, color=f"C{index}", lw=1.6, label=f"{case} (VO)")
        axis.arrow(0, 0, speed * np.cos(turn), speed * np.sin(turn),
                   color=f"C{index}", lw=1.6, head_width=0.05 * speed,
                   length_includes_head=True)
        for raw in (2.0 * turn + np.pi / 2, -np.pi / 2):
            axis.plot([0, speed * np.cos(raw)], [0, speed * np.sin(raw)],
                      color=f"C{index}", lw=1.0, ls="--", alpha=0.8)

    axis.set_xlabel("$x^\\phi$ (m)")
    axis.set_ylabel("$y^\\phi$ (m)")
    axis.set_aspect("equal")
    axis.grid(alpha=0.3)
    axis.legend(fontsize=8)
    axis.set_title(f"Figure {number} regenerated: velocity obstacle, "
                   f"tests {', '.join(cases)}", fontsize=10)
    figure.tight_layout()
    figure.savefig(os.path.join(out, f"fig_{number.replace('.', '_')}_vo.png"), dpi=150)
    plt.close(figure)


def trajectory(cases, logs_root, out, number):
    """Figure 3.10, in local NED metres rather than on a lat/lon basemap."""
    figure, axis = plt.subplots(figsize=(6.4, 5.6))

    for index, case in enumerate(cases):
        trace = load(logs_root, DIRECTORY[case])
        if trace is None:
            continue
        inside = trace[:, T] <= scenario_seconds(case)
        north, east = trace[inside, OWN_POS][:, 0], trace[inside, OWN_POS][:, 1]
        axis.plot(east, north, color=f"C{index}", lw=1.5, marker=".",
                  ms=3, label=f"{case} ownship")
        axis.plot(east[0], north[0], "o", color=f"C{index}", ms=9, mfc="none")
        intruder = trace[inside, INT_POS]
        axis.plot(intruder[:, 1], intruder[:, 0], color=f"C{index}", lw=1.0,
                  ls=":", label=f"{case} intruder")

    axis.set_xlabel("east (m)")
    axis.set_ylabel("north (m)")
    axis.set_aspect("equal")
    axis.grid(alpha=0.3)
    axis.legend(fontsize=8)
    axis.set_title(f"Figure {number} regenerated: top-down view, "
                   f"tests {', '.join(cases)}\n(local NED; the thesis plots "
                   f"lat/lon on a basemap)", fontsize=9)
    figure.tight_layout()
    figure.savefig(os.path.join(out, f"fig_{number.replace('.', '_')}_trajectory.png"), dpi=150)
    plt.close(figure)


def audit_chart(logs_root, out):
    """Measured `d_min` against Table 3.4's printed `Exp d_min`, per case."""
    labels, measured, printed = [], [], []
    for case, *_ in PRINTED:
        trace = load(logs_root, DIRECTORY[case])
        if trace is None:
            continue
        inside = trace[:, T] <= scenario_seconds(case)
        labels.append(case)
        measured.append(float(trace[inside, D_OI].min()))
        printed.append(PRINTED_BY_CASE[case][6])

    figure, (bars, scatter) = plt.subplots(1, 2, figsize=(12.5, 4.6),
                                           gridspec_kw={"width_ratios": [2, 1]})
    x = np.arange(len(labels))
    bars.bar(x - 0.2, printed, 0.4, label="Table 3.4, printed", color="0.65")
    bars.bar(x + 0.2, measured, 0.4, label="measured from the logs", color="C0")
    bars.axhline(1.0, color="crimson", lw=1.2, ls="--", label="$r_{pz}$ = 1 m")
    bars.set_xticks(x)
    bars.set_xticklabels(labels, rotation=45, fontsize=8)
    bars.set_ylabel("$d_{min}$ (m)")
    bars.set_title("Table 3.4 `Exp $d_{min}$` audited against the 2021 traces",
                   fontsize=10)
    bars.legend(fontsize=8)
    bars.grid(alpha=0.3, axis="y")

    scatter.plot([0, 6], [0, 6], "k-", lw=1.0, alpha=0.5)
    scatter.scatter(printed, measured, s=30, color="C0", zorder=3)
    for label, p, m in zip(labels, printed, measured):
        if abs(m - p) > 0.05:
            scatter.annotate(label, (p, m), fontsize=8,
                             xytext=(4, -8), textcoords="offset points")
    scatter.set_xlabel("printed (m)")
    scatter.set_ylabel("measured (m)")
    scatter.set_aspect("equal")
    scatter.grid(alpha=0.3)
    scatter.set_title("agreement; labelled where > 0.05 m", fontsize=10)

    figure.tight_layout()
    figure.savefig(os.path.join(out, "table_3_4_audit.png"), dpi=150)
    plt.close(figure)


def unfigured_cases(logs_root, out):
    """Separation for the twelve cases the thesis publishes no figure for."""
    cases = [c for c, *_ in PRINTED if c not in ("16a", "16b", "23a", "23b", "23c")]
    figure, axes = plt.subplots(4, 4, figsize=(13, 10), sharex=False)

    for axis, case in zip(axes.ravel(), cases):
        trace = load(logs_root, DIRECTORY[case])
        if trace is None:
            axis.set_visible(False)
            continue
        window = scenario_seconds(case)
        inside = trace[:, T] <= window
        floor = trace[inside, D_OI].min()
        axis.plot(trace[inside, T], trace[inside, D_OI], color="C0", lw=1.4)
        axis.axhline(1.0, color="k", lw=1.0)
        axis.set_xlim(0, window)
        axis.set_ylim(0, 15)
        axis.grid(alpha=0.3)
        axis.set_title(f"test {case}: measured {floor:.2f} m, "
                       f"printed {PRINTED_BY_CASE[case][6]:.2f} m", fontsize=8)

    for axis in axes.ravel()[len(cases):]:
        axis.set_visible(False)
    figure.suptitle("The twelve test cases Chapter 3 publishes no figure for "
                    "(separation; $r_{pz}$ = 1 m)", fontsize=11)
    figure.tight_layout()
    figure.savefig(os.path.join(out, "unfigured_cases_separation.png"), dpi=150)
    plt.close(figure)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--logs", default=DEFAULT_LOGS)
    parser.add_argument("--out", default="results/flight_figures")
    args = parser.parse_args()

    os.makedirs(args.out, exist_ok=True)

    sixteen, twentythree = ["16a", "16b"], ["23a", "23b", "23c"]
    velocity_response(sixteen, args.logs, args.out, "3.8", sim=SIM_DIRECTORY["16a"])
    separation(sixteen, args.logs, args.out, "3.9", sim=SIM_DIRECTORY["16a"])
    trajectory(sixteen, args.logs, args.out, "3.10")
    velocity_obstacle(sixteen, args.logs, args.out, "3.11")
    velocity_response(twentythree, args.logs, args.out, "3.12")
    separation(twentythree, args.logs, args.out, "3.13")
    velocity_obstacle(twentythree, args.logs, args.out, "3.14")
    audit_chart(args.logs, args.out)
    unfigured_cases(args.logs, args.out)

    print(f"wrote {len(os.listdir(args.out))} files to {args.out}")


if __name__ == "__main__":
    main()
