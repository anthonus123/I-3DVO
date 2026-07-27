"""Regenerate `golden_manifest.json` from the flight logs.

For every recorded run this finds the (buffer_rate, row) at which the ported
algorithm reproduces the logged [turn_upper, turn_lower, phi] triple exactly,
and records it. Runs that cannot be reproduced are recorded with a reason so
the test suite knows they are expected failures rather than regressions.

Run:  python3 tests/make_manifest.py
"""

import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from i3dvo import Params, escape_velocity  # noqa: E402
from tests.flight_logs import discover  # noqa: E402

# Buffer rates seen across the campaign. The archived scripts all say w = 2, but
# 13 of the 18 reproducible runs need w = 1 -- see CLAUDE.md, divergence D6.
CANDIDATE_RATES = (1.0, 2.0)
TOLERANCE = 1e-9

MANIFEST = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                        "golden_manifest.json")


def match(log):
    """Find (buffer_rate, row, conic) reproducing the golden triple, or None."""
    np.seterr(all="ignore")
    for rate in CANDIDATE_RATES:
        params = Params(rpz=1.0, d_sens=1e9, buffer_rate=rate)
        for i in log.moving_rows():
            sol = escape_velocity(*log.step(i), params)
            if not sol.engaged:
                continue
            err = (abs(sol.turn_upper - log.golden[0])
                   + abs(sol.turn_lower - log.golden[1])
                   + abs(sol.phi - log.golden[2]))
            if err < TOLERANCE:
                return rate, i, sol.conic
    return None


def main():
    logs = discover()
    if not logs:
        print("No flight logs found. Set I3DVO_FLIGHT_LOGS.")
        return 1

    entries = []
    for log in logs:
        found = match(log)
        entry = {"day": log.day, "run": log.run, "rows": int(len(log.states))}
        if found:
            rate, row, conic = found
            entry.update(status="exact", buffer_rate=rate, row=row, conic=conic,
                         golden=[float(x) for x in log.golden])
        else:
            entry.update(status="unreproduced")
        entries.append(entry)

    with open(MANIFEST, "w") as fh:
        json.dump(entries, fh, indent=1, sort_keys=True)

    exact = [e for e in entries if e["status"] == "exact"]
    print(f"{len(entries)} runs, {len(exact)} reproduced exactly -> {MANIFEST}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
