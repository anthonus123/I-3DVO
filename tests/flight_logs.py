"""Loader for the August 2021 flight-test logs.

The logs live outside this repo (they are the historical record and are not
copied in). Point `I3DVO_FLIGHT_LOGS` at the directory holding the
`Flight Test <month> <day>` folders to enable the golden regression tests.

Log layout, per run directory:
  InitPos[...]  -- (N, 21) state trace, columns below
  Results[...]  -- (3,)   [turn_upper, turn_lower, phi] from the LAST engaged step
  VO[...]       -- (400,) [xcircle(100), ycircle(100), vx(100), vy(100)]
  *.ulg         -- raw PX4 log (not parsed here)

Only the August 17 runs carry the text logs; the custom logger was written
mid-campaign, so August 5 and 12 left PX4 ulogs only.
"""

import os

import numpy as np

_ARCHIVE = "/home/anthony/Documents/GitRepos/TonySimulinkCode/Linux_Testing"

# Two sources in the same format: the real flights, and the Gazebo SITL runs
# that preceded and followed them (Section 3.2). Separate with os.pathsep to
# override.
DEFAULT_ROOTS = (f"{_ARCHIVE}/Flight Test Results",
                 f"{_ARCHIVE}/Simulation results")

# Column layout of the InitPos matrix (21 columns).
T = 0
OWN_POS = slice(1, 4)
OWN_VEL = slice(4, 7)
OWN_ATT = slice(7, 10)      # roll/pitch/yaw in degrees
INT_POS = slice(10, 13)
INT_VEL = slice(13, 16)
D_OI = 16
RPZ = 17
V_TARGET = slice(18, 21)


def logs_roots():
    override = os.environ.get("I3DVO_FLIGHT_LOGS")
    return tuple(override.split(os.pathsep)) if override else DEFAULT_ROOTS


class FlightLog:
    """One recorded avoidance run."""

    def __init__(self, day, run, states, golden, vo_curve):
        self.day = day
        self.run = run
        self.states = states
        self.golden = golden          # [turn_upper, turn_lower, phi]
        self.vo_curve = vo_curve      # may be None

    @property
    def name(self):
        return f"{self.day}/{self.run}"

    def step(self, i):
        """Ownship and intruder state at row i, as (x_own, v_own, x_int, v_int)."""
        r = self.states[i]
        return r[OWN_POS], r[OWN_VEL], r[INT_POS], r[INT_VEL]

    def moving_rows(self):
        """Rows where the ownship has a usable velocity (the law needs a heading)."""
        return [i for i, r in enumerate(self.states)
                if np.linalg.norm(r[OWN_VEL]) > 1e-9]


def _read(path):
    """Load a whitespace-separated array, or None if the file is empty/absent."""
    if not os.path.exists(path) or os.path.getsize(path) == 0:
        return None
    data = np.loadtxt(path)
    return data if data.size else None


def discover(roots=None):
    """Every run across all roots that has a state trace and a golden Results."""
    found = []
    for root in (roots or logs_roots()):
        found.extend(_discover_one(root))
    return found


def _discover_one(root):
    if not os.path.isdir(root):
        return []

    found = []
    for day in sorted(os.listdir(root)):
        day_dir = os.path.join(root, day)
        if not os.path.isdir(day_dir):
            continue

        for run in sorted(os.listdir(day_dir)):
            run_dir = os.path.join(day_dir, run)
            if not os.path.isdir(run_dir):
                continue

            names = os.listdir(run_dir)
            init = next((n for n in names if n.startswith("InitPos")), None)
            results = next((n for n in names if n.startswith("Results")), None)
            vo = next((n for n in names if n.startswith("VO")), None)
            if init is None or results is None:
                continue

            states = _read(os.path.join(run_dir, init))
            golden = _read(os.path.join(run_dir, results))
            if states is None or golden is None:
                continue
            if states.ndim != 2 or states.shape[1] != 21 or golden.shape != (3,):
                continue

            found.append(FlightLog(day, run, states, golden,
                                   _read(os.path.join(run_dir, vo)) if vo else None))
    return found
