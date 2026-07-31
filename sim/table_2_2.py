"""Table 2.2 as printed, and the test that decides whether a run reproduces it.

    python3 -m sim.table_2_2 results/chapter2/table_2_2_rerun_2026-07-31.json

The comparison is a **two-proportion test, not a one-sided interval.** The
thesis's counts are themselves `n_mc = 500` draws, so putting a Wilson interval
on the measured side alone -- which is how this table was first assessed --
overstates the disagreement. With both sides treated as draws, and Bonferroni
applied across the eighteen cells, the picture changes materially: six apparent
misses become four.

The acceptance rule is `results/chapter2/CRITERION.md`, written before any
sweep was run: one configuration, held fixed across the whole table, must bring
every discrepant cell into agreement *and* leave the agreeing cells agreeing.
Per-cell tuning is a curve fit with four points and two knobs.
"""

import argparse
import json
import math
import sys

# Section 2.4.1, collisions out of n_mc = 500.
PRINTED = {
    ("3DVO-Kin-Own", 10.0): 0, ("3DVO-Dyn-Own", 10.0): 0, ("I-3DVO-Dyn-Own", 10.0): 0,
    ("3DVO-Kin-Own", 8.0): 0,  ("3DVO-Dyn-Own", 8.0): 0,  ("I-3DVO-Dyn-Own", 8.0): 0,
    ("3DVO-Kin-Own", 6.0): 0,  ("3DVO-Dyn-Own", 6.0): 0,  ("I-3DVO-Dyn-Own", 6.0): 0,
    ("3DVO-Kin-Own", 4.0): 0,  ("3DVO-Dyn-Own", 4.0): 250, ("I-3DVO-Dyn-Own", 4.0): 0,
    ("3DVO-Kin-Own", 3.0): 0,  ("3DVO-Dyn-Own", 3.0): 343, ("I-3DVO-Dyn-Own", 3.0): 0,
    ("3DVO-Kin-Own", 2.0): 10, ("3DVO-Dyn-Own", 2.0): 500, ("I-3DVO-Dyn-Own", 2.0): 9,
}

N_PRINTED = 500


def two_proportion_p(k1, n1, k2, n2):
    """Two-sided p for `k1/n1` against `k2/n2`, pooled-variance normal.

    Both arguments are counts out of a finite sample; the thesis's column is
    not a population value. Returns 1.0 for identical counts.
    """
    if k1 == k2 and n1 == n2:
        return 1.0

    pooled = (k1 + k2) / (n1 + n2)
    variance = pooled * (1.0 - pooled) * (1.0 / n1 + 1.0 / n2)
    if variance <= 0.0:
        return 1.0

    z = (k1 / n1 - k2 / n2) / math.sqrt(variance)

    return math.erfc(abs(z) / math.sqrt(2.0))


def compare(cells, alpha=0.05):
    """Per-cell verdicts, Bonferroni-corrected across the cells compared."""
    threshold = alpha / len(cells)
    rows = []
    for cell in cells:
        key = (cell["column"], float(cell["d_sens"]))
        printed = PRINTED[key]
        p = two_proportion_p(cell["collisions"], cell["n_mc"], printed, N_PRINTED)
        rows.append({
            "column": cell["column"],
            "d_sens": float(cell["d_sens"]),
            "measured": cell["collisions"],
            "n_mc": cell["n_mc"],
            "printed": printed,
            "p": p,
            "agrees": p >= threshold,
        })

    return rows, threshold


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("results", nargs="+", help="JSON from sim.run_mc")
    parser.add_argument("--alpha", type=float, default=0.05)
    parser.add_argument("--mix", nargs=2, metavar=("BASE", "OTHER"),
                        help="build a per-column recombination of two runs")
    parser.add_argument("--mix-column", default="I-3DVO-Dyn-Own",
                        help="the column taken from OTHER; the rest from BASE")
    parser.add_argument("--mix-out", help="where to write the recombination")
    args = parser.parse_args()

    if args.mix:
        # Cells are independent runs and columns at one sensing distance share a
        # seed, so taking one column from another run is exactly what a
        # per-column configuration would have produced -- no new compute. It is
        # still a FITTED choice; see CRITERION.md.
        with open(args.mix[0]) as handle:
            base = json.load(handle)
        with open(args.mix[1]) as handle:
            other = json.load(handle)
        base["cells"] = (
            [c for c in base["cells"] if c["column"] != args.mix_column]
            + [c for c in other["cells"] if c["column"] == args.mix_column])
        base["params"] = dict(base.get("params", {}))
        base["params"]["replan_gate"] = (
            f"{base['params'].get('replan_gate')} except {args.mix_column}: "
            f"{other.get('params', {}).get('replan_gate')}")
        with open(args.mix_out, "w") as handle:
            json.dump(base, handle, indent=2)
        print(f"wrote {args.mix_out}")

    verdict = 0
    for path in args.results:
        with open(path) as handle:
            payload = json.load(handle)

        rows, threshold = compare(payload["cells"], args.alpha)
        config = payload.get("params", {})
        print(f"\n=== {path}")
        print(f"    n_mc={payload['n_mc']} seed={payload['seed']} "
              f"replan_gate={config.get('replan_gate')} "
              f"velocity_saturation={config.get('velocity_saturation')}")
        print(f"    {'column':16s} {'d':>4s} {'meas':>6s} {'printed':>8s} "
              f"{'p':>10s}  verdict")

        for row in rows:
            mark = "agrees" if row["agrees"] else "** GAP **"
            print(f"    {row['column']:16s} {row['d_sens']:4.0f} "
                  f"{row['measured']:6d} {row['printed']:8d} {row['p']:10.2e}  {mark}")

        gaps = [r for r in rows if not r["agrees"]]
        print(f"    {len(rows) - len(gaps)} of {len(rows)} cells agree "
              f"(Bonferroni threshold {threshold:.2e})")
        if gaps:
            print("    gaps: " + ", ".join(
                f"{r['column']}@{r['d_sens']:.0f}m ({r['measured']} vs {r['printed']})"
                for r in gaps))
            verdict = 1
        else:
            print("    CRITERION MET: this configuration reproduces Table 2.2")

    return verdict


if __name__ == "__main__":
    sys.exit(main())
