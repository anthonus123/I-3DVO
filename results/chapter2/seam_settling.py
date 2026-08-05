"""Seam test: swap the table lookup for the reduced model, change nothing else.

    PYTHONPATH=. python3 results/chapter2/seam_settling.py \
        --runs 200 --workers 8 --cells 10 6 4 3

Write-up in `results/chapter2/SETTLING_MODEL.md`.

The discriminating cell is `d_sens = 10 m`, where PROJECTED.md records a
saturated fraction of 0.000 -- nothing saturates there, so `t_settle` passes
straight through to the commanded turn, and that is where the projection's
29.6 deg advantage over `always90` lives. 3 m is carried as the opposite
extreme (saturated fraction 0.915).
"""
import argparse
import json
import numpy as np

from sim import settling_model
import sim.experiment_projected as ep
from sim.experiment_direction import cached_table


def model_settle(grid, raw, phi):
    """Same signature as `ep.settle_seconds`; `grid` is ignored."""
    turn = abs(float(raw))
    clock = float(phi) + (np.pi if raw < 0 else 0.0)
    target = np.array([np.cos(turn),
                       np.sin(turn) * np.cos(clock),
                       np.sin(turn) * np.sin(clock)])
    settled = settling_model.response(target, t_max=6.0)
    return 6.0 if settled is None else settled


def run_arm_keeping_turns(arm, grid, d_sens, runs, workers):
    """`ep.run_arm`, but the per-command turns survive -- the 10 m statistic
    PROJECTED.md reports is the spread of the *unsaturated* commands."""
    import multiprocessing
    scenarios = ep.sample_population(runs, d_sens)
    with multiprocessing.Pool(workers, initializer=ep._init_worker,
                              initargs=(arm, grid, d_sens)) as pool:
        outcomes = pool.map(ep._fly, scenarios)
    turns, sats, hits, seps = [], [], [], []
    for hit, separation, _gain, commanded, _iters, saturated in outcomes:
        hits.append(int(hit))
        if not hit:
            seps.append(separation)
        turns.extend(commanded)
        sats.extend(saturated)
    return {"collisions": sum(hits), "per_run": hits,
            "turns": turns, "saturated": sats,
            "sep_p5": float(np.percentile(seps, 5)) if seps else None}


def summarise(row):
    t = np.array(row["turns"])
    free = t[t < 89.999]
    frac = float(np.mean(row["saturated"])) if row["saturated"] else float("nan")
    if len(free) == 0:
        return f"saturated {frac:5.3f}  (no unsaturated commands)"
    return (f"saturated {frac:5.3f}  unsaturated n={len(free):>3d} "
            f"min/median/max {free.min():5.1f} / {np.median(free):5.1f} / "
            f"{free.max():5.1f} deg")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--runs", type=int, default=200)
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--cells", type=float, nargs="+", default=[10.0, 3.0])
    args = parser.parse_args()

    np.seterr(all="ignore")
    grid, _ = cached_table()
    table_fn = ep.settle_seconds

    out = {}
    for d in args.cells:
        rows = {}
        for label, fn in (("table", table_fn), ("model", model_settle)):
            ep.settle_seconds = fn
            rows[label] = run_arm_keeping_turns("projected_floor", grid, d,
                                                args.runs, args.workers)
            print(f"d_sens {d:>4.1f}  {label:5s}  "
                  f"collisions {rows[label]['collisions']:>3d}  "
                  f"sep_p5 {rows[label]['sep_p5']:.4f}  {summarise(rows[label])}",
                  flush=True)
        a, b = rows["table"]["per_run"], rows["model"]["per_run"]
        ta = np.array(rows["table"]["turns"])
        tb = np.array(rows["model"]["turns"])
        agree = int((np.array(rows["table"]["saturated"]) ==
                     np.array(rows["model"]["saturated"])).sum()) \
            if len(rows["table"]["saturated"]) == len(rows["model"]["saturated"]) else -1
        print(f"          -> collision flips {sum(1 for x,y in zip(a,b) if x!=y)}/{len(a)}"
              f"   saturation-flag agreement {agree}/{len(rows['table']['saturated'])}"
              f"   max |turn shift| "
              f"{np.abs(ta-tb).max() if len(ta)==len(tb) else float('nan'):.4f} deg\n",
              flush=True)
        out[str(d)] = {k: {kk: vv for kk, vv in v.items() if kk != "turns"}
                       for k, v in rows.items()}

    json.dump(out, open("results/chapter2/seam_settling.json", "w"), indent=2)


if __name__ == "__main__":
    main()
