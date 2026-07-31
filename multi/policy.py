"""Choosing one velocity that clears every obstacle at once.

The thesis restricts the escape to the ownship's current speed (`k = 1` unless
the short-sensing speed-up fires), so the search space is the **sphere** of
radius `|v_o|`. Each velocity obstacle removes a region from that sphere, and
the task is to find the point of the remaining set closest in angle to the
current heading.

Why this is not the thesis's search with a bigger loop: the single-intruder
method reduces the sphere to a *circle* by choosing an avoidance plane, then
solves a conic intersection in closed form. With N intruders there is no plane
that is simultaneously optimal, and the feasible set on the sphere is the
complement of a union of cone traces -- non-convex, possibly disconnected, and
possibly empty. There is no closed form to fall back on, so the selection here
is a search: a quasi-uniform lattice for the direction, then a bisection along
one great circle for the angle.

**Continuous re-planning is a requirement of the method, not a refinement.**
With one intruder the geometry is monotone and a single escape command is often
enough -- which is what `ode4.m`'s 1e-5 gate silently assumed. With several, a
velocity that clears all obstacles now can be inside a different one two
seconds later, because the obstacles move relative to one another. Section
"Results" of the paper measures exactly this.
"""

from dataclasses import dataclass

import numpy as np

from .obstacle import any_contains, blocked_mask

# Golden-angle lattice; the mean spacing on a unit sphere is about 2/sqrt(N)
# radians, so 4096 points is roughly 1.8 degrees -- finer than the turn angles
# this problem produces, and the bisection below refines the accepted one.
LATTICE_POINTS = 4096
BISECTION_STEPS = 24


@dataclass(frozen=True)
class Choice:
    """What the policy decided, and enough to explain it."""

    velocity: np.ndarray
    engaged: bool               # was any obstacle violated by the current velocity?
    feasible: bool              # was a clear velocity found at all?
    turn: float                 # angle from the current velocity, radians
    binding: int                # obstacles active at the moment of choosing


def fibonacci_sphere(count):
    """`count` quasi-uniformly spread unit vectors, by the golden-angle spiral.

    Deterministic, so a run is reproducible without carrying an RNG, and it has
    no clustering at the poles -- which a naive lat/lon grid would have, and
    which would bias the search toward vertical escapes.
    """
    indices = np.arange(count) + 0.5
    z = 1.0 - 2.0 * indices / count
    radius = np.sqrt(np.maximum(0.0, 1.0 - z * z))
    theta = np.pi * (1.0 + 5.0 ** 0.5) * indices

    return np.column_stack((radius * np.cos(theta), radius * np.sin(theta), z))


_LATTICE = fibonacci_sphere(LATTICE_POINTS)


def _slerp(a, b, t):
    """Great-circle interpolation between two unit vectors."""
    dot = float(np.clip(a @ b, -1.0, 1.0))
    omega = np.arccos(dot)
    if omega < 1e-12:
        return a.copy()

    return (np.sin((1.0 - t) * omega) * a + np.sin(t * omega) * b) / np.sin(omega)


def _refine(heading, target, speed, obstacles):
    """Smallest turn along the great circle to `target` that is still clear.

    The lattice gives a feasible direction; this recovers the turn angle to a
    tolerance far below the lattice spacing, which matters because the turn
    angle is the quantity compared against the thesis.
    """
    low, high = 0.0, 1.0
    for _ in range(BISECTION_STEPS):
        middle = 0.5 * (low + high)
        if any_contains(obstacles, speed * _slerp(heading, target, middle)):
            low = middle
        else:
            high = middle

    return _slerp(heading, target, high)


def select(v_own, obstacles, restrict_upward=False):
    """The minimum-turn velocity clearing every obstacle, at unchanged speed.

    Returns the current velocity unchanged when nothing is violated, so the
    caller can stream this every cycle and it acts only when it must.

    `restrict_upward` reproduces the flown D2 behaviour (every escape is a
    climb, so the quadrotor never thrusts toward the ground). It is **off by
    default here**: with several obstacles the upward half-sphere is often
    entirely covered, and Section 3.3.4 of the thesis already records that the
    restriction caused failure 16a and may have caused 23c.
    """
    v_own = np.asarray(v_own, dtype=float)
    speed = float(np.linalg.norm(v_own))

    if speed == 0.0 or not obstacles:
        return Choice(v_own, False, True, 0.0, 0)

    binding = sum(1 for o in obstacles if o.contains(v_own))
    if binding == 0:
        return Choice(v_own, False, True, 0.0, 0)

    heading = v_own / speed
    candidates = _LATTICE[_LATTICE[:, 2] <= 0.0] if restrict_upward else _LATTICE

    # One vectorised pass over the whole lattice, then nearest-first among the
    # survivors: the first clear direction is the minimum-turn one to within
    # the lattice spacing, and the bisection tightens it from there.
    clear = ~blocked_mask(obstacles, speed * candidates)
    if clear.any():
        survivors = candidates[clear]
        best = survivors[int(np.argmax(survivors @ heading))]
        refined = _refine(heading, best, speed, obstacles)
        turn = float(np.arccos(np.clip(heading @ refined, -1.0, 1.0)))

        return Choice(speed * refined, True, True, turn, binding)

    # Every sampled direction is inside some obstacle. Report it rather than
    # returning something arbitrary: an empty feasible set is a real outcome of
    # the multi-intruder problem and the caller must be able to see it.
    return Choice(v_own, True, False, 0.0, binding)
