"""Choosing one velocity that clears every obstacle at once.

The thesis restricts the escape to the ownship's current speed (`k = 1` unless
the short-sensing speed-up fires), so the search space is the **sphere** of
radius `|v_o|`. Each velocity obstacle removes a region from that sphere, and
the task is to find the point of the remaining set closest in angle to the
current heading. `select`'s optional `speed_gains` generalises the thesis's
speed-up to N intruders by searching a ladder of such spheres; it is off by
default, and why that matters is in that function's docstring.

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
    gain: float = 1.0           # speed multiplier the escape was found at (`k`)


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

    At `speed > |v_own|` -- the speed-ladder rungs -- `t = 0` is no longer
    necessarily blocked: flying straight ahead *faster* can already be clear,
    because the obstacle cones have their apexes at the intruder velocities and
    do not scale with the shell. The bisection handles that without a special
    case, driving `high` to zero and returning the heading itself, which is a
    pure speed increase with no turn -- precisely the thesis's Eq (2.30)
    behaviour.
    """
    low, high = 0.0, 1.0
    for _ in range(BISECTION_STEPS):
        middle = 0.5 * (low + high)
        if any_contains(obstacles, speed * _slerp(heading, target, middle)):
            low = middle
        else:
            high = middle

    return _slerp(heading, target, high)


def select(v_own, obstacles, restrict_upward=False, speed_gains=(1.0,)):
    """The minimum-turn velocity clearing every obstacle, at the smallest speed.

    Returns the current velocity unchanged when nothing is violated, so the
    caller can stream this every cycle and it acts only when it must.

    `restrict_upward` reproduces the flown D2 behaviour (every escape is a
    climb, so the quadrotor never thrusts toward the ground). It is **off by
    default here**: with several obstacles the upward half-sphere is often
    entirely covered, and Section 3.3.4 of the thesis already records that the
    restriction caused failure 16a and may have caused 23c.

    ## The speed ladder (the thesis's contribution #2, generalised)

    `speed_gains` is the ladder of multipliers `k` tried in order, searching the
    sphere of radius `k*|v_o|` at each rung. It **defaults to `(1.0,)`, which is
    exactly the speed-preserving search and returns a bit-identical `Choice`** --
    the paper's published tables were measured with that behaviour, so the
    default is not allowed to move. Pass `(1.0, 2.0, 3.0)` to enable the ladder.

    The thesis's own version (Eq 2.30) steps `k` from 1 by +1 until the
    discriminant of the turn equation turns positive, because when short sensing
    makes the conic hyperbolic, *pure turning has no solution*. The
    multi-intruder analogue of "no solution" is an empty feasible set on the
    speed sphere, and the same remedy applies for the same geometric reason:
    each obstacle is a cone with its apex at the **intruder's** velocity `v_j`,
    not at the origin, so the shell of radius `k*|v_o|` is *not* a scaled copy of
    the shell of radius `|v_o|`. Growing the shell moves it relative to every
    apex and can carry part of it outside a cone that swallowed the smaller one
    whole. Each rung is therefore re-tested from scratch against every obstacle;
    nothing about a rung can be inferred from the one below it.

    ## Why lexicographic, and what the alternative would be

    The objective is *smallest feasible gain first, then minimum turn within
    that shell* -- so `k` is only ever raised when the whole shell below is
    blocked, and among the survivors at that `k` the nearest to the current
    heading wins. This is chosen because it is the thesis's own rule ("step `k`
    until a solution exists", not "trade `k` against the turn") and because it
    is explicable: a reader can say what the policy will do without knowing a
    weight.

    The alternative is a scalarised cost, `turn + lambda*(k - 1)`, minimised over
    all rungs at once. It is rejected because `lambda` has no principled value
    anywhere in the thesis -- it would price radians against speed multiples by
    fiat -- and because it makes the default non-inert.

    **The price of the lexicographic rule is measured, not hypothetical.** On the
    paper's static sweep (2026-08-01, `d_sens = 10 m`, 400 samples per N), among
    the encounters already feasible at `k = 1` the `k = 2` shell offered a
    strictly smaller turn in 386 of 387 cases at `N = 1` and 387 of 387 at
    `N = 2`, median saving 22 to 42 degrees across `N = 1..32`. So a scalarised
    objective with any small `lambda` would speed up in essentially *every*
    encounter, which is manifestly not the thesis's "step `k` until a solution
    exists" -- it is a different law. Lexicographic keeps the speed increase a
    last resort, at the cost of turning further than necessary almost every time
    it declines to use it. It never trades safety, only aggressiveness.

    The ladder is a finite tuple, which also settles D10 by construction: the
    flown speed-up loop had no iteration cap (the port added `Params.max_gain`),
    whereas an explicit ladder cannot fail to terminate.

    ## Two things the caller should know before switching it on

    The thesis raises `k` only in the short-sensing regime, which this module
    explicitly excludes -- so using the mechanism at `d_sens = 10 m` is using it
    outside its provenance, justified by the multi-intruder empty set rather than
    by a hyperbolic conic. And `simulate.py`'s kinematic ownship is justified by
    a measurement about *turning* at unchanged speed; a `k = 3` escape is a
    larger velocity change than a 90-degree constant-speed turn, so that
    justification covers the ladder less well than it covers the default.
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

    for gain in speed_gains:
        shell = gain * speed

        # One vectorised pass over the whole lattice, then nearest-first among
        # the survivors: the first clear direction is the minimum-turn one to
        # within the lattice spacing, and the bisection tightens it from there.
        # Done per rung rather than for all rungs at once, so the overwhelming
        # majority of encounters -- resolved at `k = 1` -- pay for one pass.
        clear = ~blocked_mask(obstacles, shell * candidates)
        if clear.any():
            survivors = candidates[clear]
            best = survivors[int(np.argmax(survivors @ heading))]
            refined = _refine(heading, best, shell, obstacles)
            turn = float(np.arccos(np.clip(heading @ refined, -1.0, 1.0)))

            return Choice(shell * refined, True, True, turn, binding, gain)

    # Every sampled direction on every shell is inside some obstacle. Report it
    # rather than returning something arbitrary: an empty feasible set is a real
    # outcome of the multi-intruder problem and the caller must be able to see
    # it. The reported gain is 1.0 because no escape was flown at all.
    return Choice(v_own, True, False, 0.0, binding)
