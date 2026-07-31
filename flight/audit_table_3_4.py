"""Audit Table 3.4's `Exp d_min` column against the 2021 flight traces.

    python3 -m flight.audit_table_3_4 [--logs DIR] [--json OUT.json]

**What this is.** The August 2021 campaign's own recorder wrote a 21-column
trace per run, column 16 of which is `d_oi`. Table 3.4 reports, per test case,
the minimum separation observed. So the printed column can be recomputed from
the raw data. Nothing is re-flown and no thesis result is reproduced: this
checks *the thesis's reporting against its own logs*, which as far as
`SPIKE_LOG.md` records has never been done.

**Covers tests 8-23 only.** Tests 1-7 were flown 2021-08-12 and that day's
folders hold only PX4 `.ulg` files -- the text logger was written mid-campaign
-- so there is no trace to audit.

The self-check that makes the whole thing falsifiable: Section 3.3.1 defines a
failure as `d_oi < r_pz` at any instant and names exactly two, 16a and 23c. So
exactly two measured minima must fall below `r_pz`, and they must be those two.
If a third appears, or either of those does not, the directory selection or the
averaging window is wrong -- not the thesis.
"""

import argparse
import json
import os

import numpy as np

from flight.table_3_4 import (DIRECTORY, PRINTED, SIM_AMBIGUOUS, SIM_DIRECTORY,
                             SIM_ROOT, UNTABULATED, scenario_seconds)

DEFAULT_LOGS = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), os.pardir, os.pardir,
    "TonySimulinkCode", "Linux_Testing", "Flight Test Results",
    "Flight Test August 17")

# Column layout of the campaign recorder; see flight/recorder.py.
T, OWN_POS, OWN_VEL, INT_POS, D_OI, RPZ = 0, slice(1, 4), slice(4, 7), slice(10, 13), 16, 17

# Table 3.3: the intruder's start is given relative to this point, and the
# collision point is 10 m north of where the ownship was when the scenario began.
COLLISION_POINT = np.array([10.0, 0.0, 0.0])


def load(logs_root, directory):
    """The trace for one run, or None if the directory has no usable data."""
    path = os.path.join(logs_root, directory)
    if not os.path.isdir(path):
        return None

    traces = [f for f in os.listdir(path) if f.startswith("InitPos")]
    if not traces:
        return None

    table = np.loadtxt(os.path.join(path, traces[0]))

    return table if table.ndim == 2 and len(table) > 1 else None


def audit_case(logs_root, case, printed):
    trace = load(logs_root, DIRECTORY[case])
    if trace is None:
        return None

    window = scenario_seconds(case)
    inside = trace[:, T] <= window

    # Where the intruder started, relative to the collision point, recovered
    # from the trace itself. This is the same quantity Table 3.4 tabulates as
    # `x_i`, so it independently checks that this directory is that row.
    x_i = trace[0, INT_POS] - (trace[0, OWN_POS] + COLLISION_POINT)

    return {
        "case": case,
        "directory": DIRECTORY[case],
        "printed_exp_dmin": printed[6],
        "printed_sim_dmin": printed[5],
        "printed_outcome": printed[7],
        "printed_x_i": list(printed[3]),
        "recovered_x_i": [round(float(v), 2) for v in x_i],
        "measured_dmin_scenario": round(float(trace[inside, D_OI].min()), 3),
        "measured_dmin_full": round(float(trace[:, D_OI].min()), 3),
        "rpz": round(float(trace[0, RPZ]), 2),
        "duration_s": round(float(trace[-1, T]), 2),
        "samples": int(len(trace)),
    }


# What Sections 3.3.3 and 3.3.4 assert *about* Figures 3.11 and 3.14, in the
# thesis's own words and numbers. All three are recomputable from the logged
# `Results` triple and `VO` curve, so all three are checked rather than admired.
FIGURE_CLAIMS = {
    "16a": {"phi": 0.367, "centroid": -0.40},
    "16b": {"phi": 0.902, "centroid": 0.14},
}


def audit_figure_claims(logs_root):
    """Check the phi and VO-centroid values Section 3.3.3 quotes for 16a/16b.

    The centroid is the midpoint of the conic's `y_phi` extent -- the quantity
    Section 3.3.3 calls "the offset of the centroid of the velocity obstacle
    about the y_phi = 0 line", and the whole of its explanation for why 16a
    failed where 16b passed.
    """
    from flight.plot_flight_tests import results_and_vo

    rows = []
    for case in ("16a", "16b", "23a", "23b", "23c"):
        diagnostics, curve = results_and_vo(logs_root, DIRECTORY[case])
        if curve is None or diagnostics is None:
            continue
        y_phi = curve[300:400]
        rows.append({
            "case": case,
            "phi": round(float(diagnostics[2]), 3),
            "turn": round(float(diagnostics[1]), 3),
            "turn_over_half_pi": round(float(abs(diagnostics[1]) / (np.pi / 2)), 3),
            "vo_centroid_y_phi": round(float(0.5 * (y_phi.max() + y_phi.min())), 3),
            "claimed": FIGURE_CLAIMS.get(case),
        })

    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--logs", default=DEFAULT_LOGS)
    parser.add_argument("--json")
    args = parser.parse_args()

    rows = []
    for printed in PRINTED:
        row = audit_case(args.logs, printed[0], printed)
        if row is None:
            print(f"  !! {printed[0]}: no trace at {DIRECTORY[printed[0]]}")
            continue
        rows.append(row)

    print(f"{'case':5s} {'printed':>8s} {'measured':>9s} {'delta':>7s} "
          f"{'full':>7s} {'outcome':>8s}  x_i printed -> recovered")
    for r in rows:
        delta = r["measured_dmin_scenario"] - r["printed_exp_dmin"]
        flag = " " if abs(delta) <= 0.05 else "*"
        print(f"{r['case']:5s} {r['printed_exp_dmin']:8.2f} "
              f"{r['measured_dmin_scenario']:9.3f} {delta:+7.2f}{flag} "
              f"{r['measured_dmin_full']:7.3f} {r['printed_outcome']:>8s}  "
              f"{r['printed_x_i']} -> {r['recovered_x_i']}")

    # The falsifiable check.
    breaches = [r["case"] for r in rows if r["measured_dmin_scenario"] < r["rpz"]]
    print(f"\nmeasured d_min < r_pz in: {breaches or 'none'}")
    print("Section 3.3.1 names exactly: ['16a', '23c']")
    print("SELF-CHECK " + ("PASSES" if breaches == ["16a", "23c"] else "FAILS"))

    agree = sum(1 for r in rows
                if abs(r["measured_dmin_scenario"] - r["printed_exp_dmin"]) <= 0.05)
    print(f"\n{agree} of {len(rows)} rows agree with the printed value to 0.05 m")

    print("\nTable 3.4's `Sim d_min` against the Gazebo IRIS runs:")
    for printed in PRINTED:
        case = printed[0]
        trace = load(SIM_ROOT, SIM_DIRECTORY[case])
        if trace is None:
            continue
        window = scenario_seconds(case)
        measured = float(trace[trace[:, T] <= window, D_OI].min())
        note = ""
        if case in SIM_AMBIGUOUS:
            other = load(SIM_ROOT, SIM_AMBIGUOUS[case])
            if other is not None:
                alternate = float(other[other[:, T] <= window, D_OI].min())
                note = (f"   (a second run at this position gives {alternate:.3f}; "
                        f"the pick here is circular)")
        flag = " " if abs(measured - printed[5]) <= 0.05 else "*"
        print(f"  {case:5s} printed {printed[5]:5.2f}  measured {measured:6.3f}{flag}{note}")

    print("\nSections 3.3.3 / 3.3.4, claims about Figures 3.11 and 3.14:")
    print(f"  {'case':5s} {'phi':>7s} {'claimed':>8s} {'centroid':>9s} "
          f"{'claimed':>8s} {'turn':>7s} {'turn/(pi/2)':>12s}")
    for r in audit_figure_claims(args.logs):
        claim = r["claimed"] or {}
        print(f"  {r['case']:5s} {r['phi']:7.3f} "
              f"{claim.get('phi', float('nan')):8.3f} {r['vo_centroid_y_phi']:9.3f} "
              f"{claim.get('centroid', float('nan')):8.2f} {r['turn']:7.3f} "
              f"{r['turn_over_half_pi']:12.3f}")

    print("\nRecorded on 2021-08-17 but matching no row of Table 3.4:")
    for name, note in UNTABULATED.items():
        print(f"  {name} -- {note}")

    if args.json:
        with open(args.json, "w") as sink:
            json.dump(rows, sink, indent=2)
        print(f"\nwrote {args.json}")


if __name__ == "__main__":
    main()
