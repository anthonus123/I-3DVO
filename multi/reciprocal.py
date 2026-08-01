"""Every vehicle running the law, against every other.

The rest of this package assumes the intruders are indifferent: they fly their
own missions and never react. That is the thesis's assumption too -- the 2021
flight campaign flew a non-reactive virtual intruder -- and it is the right
assumption for uncooperative traffic. It is the wrong one for a fleet, and a
fleet is the likely deployment: several vehicles running the same avoidance law
in the same volume.

It is well known that a plain velocity obstacle applied by both parties
oscillates. Each takes the full evasion, sees the other has evaded, and evades
back; RVO exists to fix exactly this, by having each take half the deviation,
and HRVO to fix a residual side-choice failure. None of that machinery is
present here, so the question is not whether this policy is a reciprocal method
-- it is not -- but **how badly the non-reciprocal one behaves when it is used
reciprocally**, which is what someone flying a fleet would find out the hard
way.

Two measurements make that concrete:

`reversals` counts how often a vehicle's commanded turn changes sign about its
own previous command -- the signature of the reciprocal dance, and something a
single-vehicle run cannot produce.

`path_penalty` is flown distance over straight-line distance to where the
vehicle would have been. Oscillation that resolves is cheap; oscillation that
does not shows up here.
"""

from dataclasses import dataclass

import numpy as np

from . import obstacle
from .policy import select


@dataclass
class Fleet:
    """`n` vehicles, their starts and their unopposed velocities."""

    positions: np.ndarray       # (n, 3)
    velocities: np.ndarray      # (n, 3)
    t_final: float = 40.0
    t_step: float = 0.05

    @property
    def count(self):
        return len(self.positions)


def converging_fleet(rng, count=4, radius=12.0, speed=1.0, jitter=1.5):
    """`count` vehicles on a sphere, each aimed near the centre.

    The worst case for reciprocity and the standard one in the literature: a
    symmetric conflict in which every vehicle wants the same volume at the same
    time, so every pair is in conflict and no vehicle has an uncontested escape.
    `jitter` displaces each aim point off the exact centre, because a perfectly
    symmetric conflict is a measure-zero case that no real encounter reproduces
    and that flatters or damns a method for the wrong reason.
    """
    positions, velocities = [], []
    for _ in range(count):
        direction = rng.normal(size=3)
        direction /= np.linalg.norm(direction)
        start = radius * direction
        aim = jitter * rng.normal(size=3)

        heading = aim - start
        heading /= np.linalg.norm(heading)
        positions.append(start)
        velocities.append(speed * heading)

    return Fleet(positions=np.array(positions), velocities=np.array(velocities))


def run_fleet(fleet, rpz=1.0, d_sens=10.0, margin=0.5, reciprocal=True,
              speed_gains=(1.0,)):
    """Fly the fleet, with either every vehicle avoiding or only the first.

    `reciprocal=False` is the control, and it is the right one: the same
    geometry, the same law, but only vehicle 0 consults it while the rest hold
    course. Any oscillation in the reciprocal run that is absent from the
    control is caused by reciprocity and not by the geometry.
    """
    x = np.array(fleet.positions, dtype=float)
    v = np.array(fleet.velocities, dtype=float)
    nominal = np.array(fleet.velocities, dtype=float)
    start = np.array(fleet.positions, dtype=float)

    steps = int(round(fleet.t_final / fleet.t_step))
    count = fleet.count
    avoiding = range(count) if reciprocal else range(1)

    previous = [None] * count
    avoiding_set = set(avoiding)
    reversals = np.zeros(count, dtype=int)
    engagements = np.zeros(count, dtype=int)
    infeasible = np.zeros(count, dtype=int)
    flown = np.zeros(count)
    max_turn = 0.0
    min_separation = np.inf
    collided = False

    for _ in range(steps):
        gaps = np.linalg.norm(x[:, None, :] - x[None, :, :], axis=2)
        np.fill_diagonal(gaps, np.inf)

        # Only pairs with an avoiding vehicle in them are the law's business.
        # In the control run the other vehicles fly blind and pile into each
        # other at the centre, which says nothing about the law and would make
        # the control look catastrophic for the wrong reason.
        relevant = np.zeros_like(gaps, dtype=bool)
        for index in avoiding_set:
            relevant[index, :] = True
            relevant[:, index] = True
        np.fill_diagonal(relevant, False)

        min_separation = min(min_separation, float(gaps[relevant].min()))
        if gaps[relevant].min() <= rpz:
            collided = True
            break

        commanded = v.copy()
        for index in avoiding:
            others = [(x[j], v[j]) for j in range(count) if j != index]
            obstacles = obstacle.build(x[index], v[index], others, rpz, d_sens,
                                       margin=margin)
            choice = select(v[index], obstacles, speed_gains=speed_gains)
            if not choice.engaged:
                continue
            if not choice.feasible:
                infeasible[index] += 1
                continue

            engagements[index] += 1
            max_turn = max(max_turn, choice.turn)

            # A reversal: this command turns back across the previous one, i.e.
            # the vehicle is undoing what it just did. Measured against the
            # previous *command*, not the previous velocity, so that simply
            # holding a turn is not counted.
            direction = choice.velocity - v[index]
            if previous[index] is not None and float(direction @ previous[index]) < 0.0:
                reversals[index] += 1
            previous[index] = direction
            commanded[index] = choice.velocity

        v = commanded
        flown += np.linalg.norm(v, axis=1) * fleet.t_step
        x = x + v * fleet.t_step

    straight = np.linalg.norm(nominal, axis=1) * fleet.t_final
    displaced = np.linalg.norm(x - start, axis=1)

    # A collided run is cut off the instant it crosses `rpz`, so its flown
    # distance and its progress are both truncated and mean nothing -- the same
    # trap Chapter 2's clearance statistic has, and handled the same way: they
    # are reported as absent rather than as small.
    efficiency = (None if collided
                  else float(np.mean(flown / np.maximum(displaced, 1e-9))))
    progress = (None if collided
                else float(np.mean(displaced / np.maximum(straight, 1e-9))))

    return {
        "collided": bool(collided),
        "min_separation": float(min_separation),
        "reversals": int(reversals.sum()),
        "engagements": int(engagements.sum()),
        "infeasible": int(infeasible.sum()),
        "max_turn_deg": float(np.degrees(max_turn)),
        # Flown distance over net displacement: 1.0 is a straight line, and
        # large values mean the fleet milled about.
        "path_penalty": efficiency,
        "progress": progress,
    }
