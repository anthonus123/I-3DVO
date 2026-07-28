"""Numeric fingerprint of both avoidance implementations, all three conic branches.

**Refactoring guard, not a test.** The 47 golden flight runs all cut an ELLIPSE,
so the HYPERBOLA and V-shaped paths have no value-level coverage anywhere: a
green `pytest` run does *not* mean a refactor left those branches alone. Run this
before and after any change to the law's shared geometry and require EXACT
equality -- `allclose` would hide precisely the last-bit drift worth catching.

    python3 -m tests.fingerprint before.json
    #  ... refactor ...
    python3 -m tests.fingerprint after.json
    python3 -m tests.fingerprint --compare before.json after.json

Deliberately not named `test_*`: it is a two-run differential check with no
fixed expected values, so there is nothing for pytest to assert against.
"""

import json
import sys

import numpy as np

from i3dvo import Params, escape_velocity
from sim.monte_carlo import COLUMNS, run_cell
from sim.velocity_obstacle import (METHOD_OPTIMAL, METHOD_TWELVE,
                                   escape_velocity_ch2)


def encounters(n=3000, seed=0, max_range=4.0):
    """Short-range sweep, built so the law actually ENGAGES.

    A purely random sweep mostly fails the imminence test and returns before
    choosing a conic, so it would fingerprint nothing. Two choices fix that: aim
    the ownship at the intruder, and keep the intruder slow, so the relative
    velocity stays inside the cone half-angle (~20 deg at these ranges).

    There is no point trying to *construct* PLANE encounters from
    `v_int . plane_normal(phi) == 0`: `classify_conic` runs on the BUFFERED
    intruder velocity, and `buffer_velocity` shifts it along `D_vo`, destroying
    any such alignment. The plain sweep reaches all three branches on its own;
    `test_hygiene.py` pins the counts.
    """
    rng = np.random.default_rng(seed)
    x_own = np.array([0.0, 0.0, -5.0])
    out = []
    for _ in range(n):
        offset = rng.uniform(-max_range, max_range, 3)
        offset[0] = abs(offset[0]) + 1.0

        v_own = offset / np.linalg.norm(offset) * rng.uniform(2.0, 4.0)
        v_int = rng.uniform(-1.0, 1.0, 3)

        out.append((x_own, v_own, x_own + offset, v_int))
    return out


def long_range_encounters(n=1500, seed=7):
    """Longer-range sweep -- the elliptical regime the flight logs cover."""
    rng = np.random.default_rng(seed)
    x_own = np.array([-10.0, 0.0, 0.0])
    v_own = np.array([1.0, 0.0, 0.0])
    out = []
    for _ in range(n):
        x_int = np.array([rng.uniform(10.0, 13.0), rng.uniform(-8.0, 8.0),
                          rng.uniform(-8.0, 8.0)])
        out.append((x_own, v_own, x_int, -x_int / 10.0))
    return out


def record(sol):
    return [sol.conic, bool(sol.engaged), bool(sol.degenerate), int(sol.gain),
            repr(float(sol.phi)), repr(float(sol.turn_upper)),
            repr(float(sol.turn_lower)), repr(float(sol.turn_angle)),
            [repr(float(v)) for v in np.asarray(sol.v_target).ravel()],
            None if sol.vo_curve is None
            else repr(float(np.nansum(np.abs(sol.vo_curve))))]


def fingerprint():
    np.seterr(all="ignore")
    params = Params(d_sens=50.0)
    out = {}

    # Record the inputs, not just the outputs: if a future change shifts the
    # encounter set, `--compare` must fail as "inputs differ" rather than let
    # that masquerade as an output change.
    sweeps = (("short", encounters()), ("long", long_range_encounters()))
    out["_inputs"] = [[repr(float(v)) for a in e for v in np.asarray(a).ravel()]
                      for _, sweep in sweeps for e in sweep]

    for tag, sweep in sweeps:
        out[f"i3dvo_{tag}"] = [
            record(escape_velocity(a, b, c, d, params,
                                   v_current_target=np.array([1.0, 0.0, 0.0])))
            for a, b, c, d in sweep]
        for method in (METHOD_OPTIMAL, METHOD_TWELVE):
            out[f"ch2_{method}_{tag}"] = [
                record(escape_velocity_ch2(a, b, c, d, params, method))
                for a, b, c, d in sweep]

    # End-to-end: the Monte Carlo itself, small n but every column.
    mc = []
    for d_sens in (10.0, 4.0, 2.0):
        for column in COLUMNS:
            cell = run_cell(d_sens, column, 12, Params(), 20260728)
            mc.append([cell.column, cell.d_sens, cell.collisions,
                       cell.degenerate_runs, cell.gain_runs,
                       None if cell.min_clearance is None
                       else repr(cell.min_clearance)])
    out["monte_carlo"] = mc
    return out


def compare(path_a, path_b):
    a = json.load(open(path_a))
    b = json.load(open(path_b))
    if a.keys() != b.keys():
        print(f"FAIL: key sets differ {a.keys()} vs {b.keys()}")
        return 1

    # Inputs first: an output diff means nothing if the encounters moved.
    if a["_inputs"] != b["_inputs"]:
        n = sum(1 for x, y in zip(a["_inputs"], b["_inputs"]) if x != y)
        print(f"FAIL: the ENCOUNTER SET changed ({n} differ). Comparing the "
              f"outputs below would be meaningless.")
        return 1

    bad = 0
    for key in a:
        if key == "_inputs":
            continue
        if a[key] == b[key]:
            print(f"  OK   {key:28s} {len(a[key])} records identical")
            continue
        diffs = [i for i, (x, y) in enumerate(zip(a[key], b[key])) if x != y]
        print(f"  FAIL {key:28s} {len(diffs)} of {len(a[key])} records differ")
        for i in diffs[:3]:
            print(f"         [{i}] before={a[key][i]}")
            print(f"         [{i}]  after={b[key][i]}")
        bad += 1

    print("IDENTICAL" if not bad else f"{bad} SECTIONS CHANGED")
    return 1 if bad else 0


if __name__ == "__main__":
    if sys.argv[1] == "--compare":
        raise SystemExit(compare(sys.argv[2], sys.argv[3]))
    with open(sys.argv[1], "w") as fh:
        json.dump(fingerprint(), fh, indent=1)
    print(f"wrote {sys.argv[1]}")
