"""Encounters with several intruders converging on one ownship.

The thesis's Monte Carlo (`initialization_MC.m`) places one intruder at
`x in [10,13]`, `y, z in [-8,8]` and gives it the velocity that brings it to the
origin in 10 s, while the ownship flies from `[-10,0,0]` at 1 m/s. That is the
construction generalised here.

The one deliberate change is the **arrival time**. If every intruder is aimed
at the origin at `t = 10`, they all arrive together and the encounter is a
single simultaneous conflict. Staggering the arrivals over a window produces
overlapping conflicts instead, which is the regime that distinguishes the
methods: a velocity that clears the first intruder can fly into the second, and
a planner that commits once cannot recover. Both regimes are available --
`spread = 0` restores the simultaneous case.
"""

from dataclasses import dataclass, field

import numpy as np


@dataclass
class Encounter:
    """One multi-intruder scenario, in the inertial NED frame of Chapter 2."""

    x_int: np.ndarray                  # (N, 3) intruder start positions
    v_int: np.ndarray                  # (N, 3) intruder velocities
    x_own: np.ndarray = field(default_factory=lambda: np.array([-10.0, 0.0, 0.0]))
    v_own: np.ndarray = field(default_factory=lambda: np.array([1.0, 0.0, 0.0]))
    t_final: float = 15.0
    t_step: float = 0.05

    @property
    def count(self):
        return len(self.x_int)


def sample_encounter(rng, count=1, spread=2.0, t_collision=10.0,
                     x_own=(-10.0, 0.0, 0.0), v_own=(1.0, 0.0, 0.0)):
    """`count` intruders, each on a collision course with the ownship's track.

    Each intruder is aimed at where the ownship will be at its own arrival time,
    drawn from `t_collision +- spread`. The intruder start box is the thesis's:
    `x in [10,13]`, `y, z in [-8,8]` with independent signs.
    """
    x_own = np.asarray(x_own, dtype=float)
    v_own = np.asarray(v_own, dtype=float)

    positions, velocities = [], []
    for _ in range(count):
        arrival = t_collision + spread * (2.0 * rng.random() - 1.0)
        # Where the ownship will be then, if it does not manoeuvre.
        target = x_own + v_own * arrival

        start = np.array([10.0 + 3.0 * rng.random(),
                          np.copysign(8.0 * rng.random(), rng.random() - 0.5),
                          np.copysign(8.0 * rng.random(), rng.random() - 0.5)])
        # The thesis states the intruder position relative to the collision
        # point, so the start is offset from the target the same way.
        start = target + start

        positions.append(start)
        velocities.append((target - start) / arrival)

    return Encounter(x_int=np.array(positions), v_int=np.array(velocities),
                     x_own=x_own, v_own=v_own)
