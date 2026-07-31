"""Measure an AAS encounter from the two per-vehicle PX4 position logs.

    python3 ros2/measure_encounter.py results/aas/drone1.csv results/aas/drone2.csv \
        --window 1810 1900 [--json results/aas/encounter.json]

The two CSVs come from `i3dvo_avoidance/record_state.py`, one per aircraft
container. PX4's local frame is per-vehicle -- referenced to that vehicle's own
home, and AAS spawns quad `i` at gz pose `(2i, 2i)` -- so they are brought into
the ownship's frame through each file's own `ref_lat/ref_lon/ref_alt` header,
by the same `aas.geodesy` path the node uses for tracks.

Two numbers are reported, and the comparison between them is the whole point:

- the **flown** minimum separation, and
- the **counterfactual**: what the separation would have been had the ownship
  held the cruise velocity it had when the intruder first came inside `d_sens`.
  The intruder never reacts (it stands in for Chapter 3's virtual point mass),
  so freezing the ownship's velocity is the entire counterfactual.

Deliberately NOT taken from the node's own log: the separation there comes from
`/tracks` at 1 Hz with dead reckoning between updates, so it is the law's view
of the encounter rather than the encounter.
"""

import argparse
import json
import re
import sys

import numpy as np

sys.path.insert(0, __file__.rsplit("/ros2/", 1)[0])

from aas.geodesy import geodetic_to_ned  # noqa: E402


def load(path):
    """(reference, t_s, position_ned, velocity_ned) from one recorder CSV."""
    reference, rows = None, []
    for line in open(path):
        if line.startswith("#"):
            fields = dict(re.findall(r"(\w+)=([-\d.e+]+)", line))
            reference = (float(fields["ref_lat"]), float(fields["ref_lon"]),
                         float(fields["ref_alt"]))
        elif line[:1].isdigit():
            rows.append([float(x) for x in line.split(",")])

    if reference is None or not rows:
        return None

    table = np.array(rows)

    return reference, table[:, 0] / 1e6, table[:, 1:4], table[:, 4:7]


def measure(own_csv, intruder_csv, window, d_sens=10.0, step=0.02):
    own = load(own_csv)
    intruder = load(intruder_csv)
    if own is None or intruder is None:
        return None

    (ref_o, t_o, p_o, v_o), (ref_i, t_i, p_i, _) = own, intruder
    offset = geodetic_to_ned(*ref_i, *ref_o)

    lo = max(t_o[0], t_i[0], window[0])
    hi = min(t_o[-1], t_i[-1], window[1])
    if hi <= lo:
        return None

    grid = np.arange(lo, hi, step)
    resample = lambda t, a: np.column_stack([np.interp(grid, t, a[:, k]) for k in range(3)])
    ownship, tracks, velocity = resample(t_o, p_o), resample(t_i, p_i) + offset, resample(t_o, v_o)

    separation = np.linalg.norm(tracks - ownship, axis=1)
    closest = int(np.argmin(separation))

    inside = np.flatnonzero(separation <= d_sens)
    if inside.size == 0:
        return None
    detect = int(inside[0])

    # Counterfactual: the ownship holds the velocity it had at detection.
    straight = ownship[detect] + velocity[detect] * (grid - grid[detect])[:, None]
    unavoided = np.linalg.norm(tracks - straight, axis=1)[detect:]

    return {
        "spawn_offset_ned_m": [round(float(x), 3) for x in offset],
        "detect_time_s": round(float(grid[detect]), 2),
        "detect_velocity_ned_m_s": [round(float(x), 3) for x in velocity[detect]],
        "min_separation_flown_m": round(float(separation[closest]), 3),
        "min_separation_time_s": round(float(grid[closest]), 2),
        "min_separation_unavoided_m": round(float(unavoided.min()), 3),
        "ownship_altitude_at_detect_m": round(float(-ownship[detect, 2]), 3),
        "ownship_altitude_at_closest_m": round(float(-ownship[closest, 2]), 3),
        "intruder_altitude_at_closest_m": round(float(-tracks[closest, 2]), 3),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("own_csv")
    parser.add_argument("intruder_csv")
    parser.add_argument("--window", nargs=2, type=float, default=[-np.inf, np.inf],
                        metavar=("START_S", "END_S"),
                        help="simulated-time window holding the encounter")
    parser.add_argument("--d-sens", type=float, default=10.0)
    parser.add_argument("--json", help="also write the result here")
    args = parser.parse_args()

    result = measure(args.own_csv, args.intruder_csv, args.window, args.d_sens)
    if result is None:
        print("no encounter in that window (or an unreadable log)", file=sys.stderr)
        return 1

    for key, value in result.items():
        print(f"{key:34s} {value}")

    if args.json:
        with open(args.json, "w") as sink:
            json.dump(result, sink, indent=2)
        print(f"\nwrote {args.json}")

    return 0


if __name__ == "__main__":
    sys.exit(main())
