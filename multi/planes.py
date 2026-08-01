"""Jenie's discrete avoidance-plane family, as a *search set* over the sphere.

`multi/policy.py` searches the whole sphere of constant speed. Jenie et al. 2016
-- reference [27] of the thesis, the paper I-3DVO derives from and corrects two
equations in -- already handled several intruders at once, in 3D,
non-cooperatively, at constant speed, by minimum turn, over a union of velocity
obstacles; but its escape directions come from a *discrete* family of avoidance
planes (twelve, evenly spaced about the ownship velocity axis). Twelve great
circles are a measure-zero subset of the sphere. This module exists to measure
what that costs, because the difference is the paper's remaining claim to a new
search and it was previously asserted rather than measured
(`results/multi/literature.md`, "The headline finding, stated first").

## What this is, and what it is not

**It is** a faithful model of the *search set* of the twelve-plane method -- the
directions that method can consider -- evaluated against the **same** obstacle
definition (`multi.obstacle`), the **same** feasibility test (`blocked_mask`),
the **same** objective (minimum turn from the current heading at preserved
speed) and the **same** `Choice` result as `multi.policy.select`. Everything
except the set of candidate directions is held fixed, so a measured difference
isolates the discretisation of the search and nothing else.

**It is not** a reimplementation of Jenie's algorithm. It does not use the
conic-section machinery (the plane is never intersected with the cone in closed
form), it does not use their buffer velocity set, and it does not use their
danger-ordering of the candidate planes. Consequently **any difference measured
against `policy.select` is attributable to the search set only, and no number
produced with this module is a benchmark of Jenie's method as published.** That
is the single most important caveat on whatever it reports, and it belongs
beside every number it produces.

## The reading: "the escape directions reachable from plane phi"

Within an avoidance plane the ownship rotates its velocity *in that plane* --
which is exactly what `i3dvo.escape_velocity` does, rotating `v_own` about
`plane_normal(phi)` by the solved turn angle. The reachable directions at fixed
speed are therefore the great circle through `+/-v_own` lying in that plane, and
the family of `P` planes gives `P` great circles through the current heading.
The plane normals come from `i3dvo.plane_normal`, imported, so the family is the
thesis's own and not a parallel construction: for a heading along `+x` the
normals are bit-identical to `i3dvo`'s, `phi = 0` is the horizontal plane and
`phi = pi/2` the vertical one, matching `sim.velocity_obstacle._twelve_planes`.

## Five places this is deliberately made STRONGER than the published method

The comparison must not be won by handicapping the discrete family, so wherever
the reading was ambiguous the stronger one is taken:

1. **Both turn directions on every circle**, and no upward-only restriction by
   default -- unlike the flown code, which discarded its own smallest-turn
   selector and always climbed (D2).
2. **The whole circle, including turns beyond `pi/2`.** The thesis's own solver
   gives up past `pi/2` and starts raising the speed instead (Eq 2.30); here a
   170-degree reversal is an admissible escape if it is the smallest clear one.
3. **No elliptical-section filter and no danger ordering.** Section 2.1.2 keeps
   only elliptical candidates and Jenie ranks planes by conic shape, so both
   search *fewer* planes than are searched here.
4. **The exact minimum-turn clear direction**, found by bisection in the turn
   angle, rather than a conic intersection point subject to the 100-vertex
   sampling of the conic -- and with no Eq (2.32) overturning heuristic, which
   would put a hard 45-degree floor under every answer.
5. **Speed is only raised if the whole family is blocked**, and the ladder is
   the caller's, matching `policy.select` exactly.

Two further modelling choices, stated rather than buried. The family's
azimuthal phase is fixed (`phi_i = i*pi/P`, so `phi = 0` is horizontal, the
thesis's convention); it does not bias a randomly drawn geometry, and an
*adaptive* anchor would be a stronger method than Jenie's rather than a model of
it. And `n_planes` is a parameter so the experiment can refine the family:
doubling it from the same anchor **nests**, `{i*pi/12} subset {i*pi/24}`, so the
search set only ever grows and the continuum is visibly the limit of the
discrete method rather than a different thing.
"""

import numpy as np

from i3dvo import optimal_plane, plane_normal
from i3dvo.geometry import elevation_azimuth

from .obstacle import blocked_mask
from .policy import BISECTION_STEPS, Choice

N_PLANES = 12               # Jenie's count, and `sim.velocity_obstacle`'s
TURN_SAMPLES = 361          # 1 degree over the full circle; bisection does the rest

# The turn-angle grid, shared by every plane. It contains `tau = 0` so that a
# shell already clear ahead is reported as a pure speed increase with no turn,
# which is what `policy._refine` does at gains above one.
_TURNS = np.linspace(-np.pi, np.pi, TURN_SAMPLES)
_TURN_STEP = 2.0 * np.pi / (TURN_SAMPLES - 1)


def plane_angles(n_planes=N_PLANES):
    """The family `phi_i = i*pi/P`, evenly spaced about the ownship axis.

    Half a turn, not a full one: `plane_normal(phi)` and `plane_normal(phi+pi)`
    differ only in sign, so they name the same plane and the same great circle.
    The anchor at zero is what makes doubling `n_planes` nest.
    """
    return np.arange(n_planes) * np.pi / n_planes


def plane_frame(heading):
    """Orthonormal columns `(heading, right, up)` the family is built in.

    Constructed so a heading along `+x` returns the identity, i.e. exactly the
    thesis's frame: `right` is `+y`, `up` is `+z` (NED down), and the plane
    normals below are then bit-identical to `i3dvo.plane_normal`. The fallback
    reference handles a vertical heading, where the first choice is degenerate --
    the same pattern as `stream.launch`.
    """
    reference = np.array([0.0, 0.0, 1.0])
    if abs(float(heading @ reference)) > 0.9:
        reference = np.array([0.0, 1.0, 0.0])

    right = np.cross(reference, heading)
    right /= np.linalg.norm(right)

    return np.column_stack((heading, right, np.cross(heading, right)))


def plane_perpendiculars(heading, n_planes=N_PLANES):
    """`(P, 3)` in-plane directions orthogonal to the heading, one per plane.

    Rotating the heading about `plane_normal(phi)` by `tau` sweeps the great
    circle `cos(tau)*heading + sin(tau)*perpendicular`, since the heading lies
    in the plane and is therefore orthogonal to its normal. That identity is
    what lets the search be parameterised by a single angle per plane.
    """
    frame = plane_frame(heading)

    return np.array([np.cross(frame @ plane_normal(phi), heading)
                     for phi in plane_angles(n_planes)])


def _blocked(direction, shell, obstacles, restrict_upward):
    """One candidate direction: inside an obstacle, or ruled out by D2?"""
    if restrict_upward and direction[2] > 0.0:
        return True

    return bool(blocked_mask(obstacles, (shell * direction)[None, :])[0])


def _refine(tau, heading, perpendicular, shell, obstacles, restrict_upward):
    """Smallest `|tau|` on this great circle that is still clear.

    `tau` is the nearest clear grid sample over the whole family, so the sample
    one step toward zero on the same circle has smaller `|tau|` and is blocked --
    that is the bracket. Bisecting in the angle itself, rather than interpolating
    between two unit vectors, stays exact at `|tau| = pi`, where a great-circle
    interpolation divides by `sin(pi)`. Reversal is a reachable answer in the
    dense cells this module was written to measure, so that is not a hypothetical.
    """
    if tau == 0.0:
        return 0.0

    low, high = tau - np.sign(tau) * _TURN_STEP, tau
    for _ in range(BISECTION_STEPS):
        middle = 0.5 * (low + high)
        direction = np.cos(middle) * heading + np.sin(middle) * perpendicular
        if _blocked(direction, shell, obstacles, restrict_upward):
            low = middle
        else:
            high = middle

    return high


def select(v_own, obstacles, restrict_upward=False, speed_gains=(1.0,),
           n_planes=N_PLANES):
    """Minimum-turn escape restricted to `n_planes` avoidance planes.

    Same signature, same objective and the same `Choice` as
    `multi.policy.select`, plus the plane count. Returns the current velocity
    unchanged when nothing is violated, reports an empty feasible set rather
    than inventing a velocity, and raises the speed only when a whole shell is
    blocked -- all three so that a caller can swap the two selectors and measure
    the search set alone.

    The candidate set is `n_planes` great circles through the heading, sampled
    at one degree and refined by bisection; the winner is the clear sample of
    smallest turn, over the whole family, which is the same lexicographic rule
    `policy.select` applies over the lattice.
    """
    v_own = np.asarray(v_own, dtype=float)
    speed = float(np.linalg.norm(v_own))

    if speed == 0.0 or not obstacles:
        return Choice(v_own, False, True, 0.0, 0)

    binding = sum(1 for o in obstacles if o.contains(v_own))
    if binding == 0:
        return Choice(v_own, False, True, 0.0, 0)

    heading = v_own / speed
    perpendiculars = plane_perpendiculars(heading, n_planes)

    # (P, K, 3) candidates, flattened so one vectorised pass covers the family.
    directions = (np.cos(_TURNS)[None, :, None] * heading
                  + np.sin(_TURNS)[None, :, None] * perpendiculars[:, None, :])
    flat = directions.reshape(-1, 3)
    magnitude = np.abs(np.tile(_TURNS, n_planes))

    for gain in speed_gains:
        shell = gain * speed

        clear = ~blocked_mask(obstacles, shell * flat)
        if restrict_upward:
            clear &= flat[:, 2] <= 0.0
        if not clear.any():
            continue

        index = int(np.flatnonzero(clear)[np.argmin(magnitude[clear])])
        perpendicular = perpendiculars[index // TURN_SAMPLES]
        refined = _refine(_TURNS[index % TURN_SAMPLES], heading, perpendicular,
                          shell, obstacles, restrict_upward)
        direction = np.cos(refined) * heading + np.sin(refined) * perpendicular

        return Choice(shell * direction, True, True, abs(refined), binding, gain)

    # Every direction reachable from every plane, on every shell, is inside some
    # obstacle. This is the outcome the whole comparison is about: the global
    # search may well find an escape here, and the difference is the measurement.
    return Choice(v_own, True, False, 0.0, binding)


def i3dvo_plane_angle(heading, obstacle_):
    """The plane I-3DVO itself would choose, for one intruder. Eqs (2.24)/(2.25).

    Contribution 1 of the thesis: rather than search a family, take the plane
    whose conic section with the collision cone is closest to a circle, in
    closed form, from the elevation and azimuth of the line of sight. The angles
    are computed in the frame `plane_frame` builds, which is the thesis's frame
    (heading along `+x`), so `optimal_plane` receives exactly what it receives
    in `i3dvo.escape_velocity`.

    D8 and D12 ride along deliberately and are not repaired here: plain
    `arctan` loses the quadrant behind the ownship, and the division by
    `sin(theta)` makes a perfectly level encounter singular. Repairing them
    would measure a rule the thesis does not have. It does mean a share of the
    encounters below are decided by a degenerate plane, which is a property of
    the rule being measured.
    """
    frame = plane_frame(heading)
    local = frame.T @ obstacle_.relative_position
    theta, psi = elevation_azimuth(np.zeros(3), local)

    return float(optimal_plane(theta, psi))


def select_i3dvo(v_own, obstacles, restrict_upward=False, speed_gains=(1.0,)):
    """I-3DVO's own rule, carried to N intruders the only way it can be.

    One plane, chosen in closed form for the intruder actually being resolved --
    the nearest one violating the current velocity -- and then the same
    admissibility test Jenie applies with twelve: keep only escape directions
    that lie outside **every** obstacle. This is not a straw man. It is what the
    thesis's construction does when more than one aircraft is present, and it is
    the measurement that says what contribution 1 costs at `N > 1`.

    The candidate set is a single great circle, where `select` searches a sphere
    and `planes.select` searches twelve circles.
    """
    v_own = np.asarray(v_own, dtype=float)
    speed = float(np.linalg.norm(v_own))

    if speed == 0.0 or not obstacles:
        return Choice(v_own, False, True, 0.0, 0)

    binding_obstacles = [o for o in obstacles if o.contains(v_own)]
    if not binding_obstacles:
        return Choice(v_own, False, True, 0.0, 0)

    heading = v_own / speed
    # `build` sorts nearest first, so the first binding obstacle is the nearest
    # one the ownship is actually flying into -- the intruder I-3DVO resolves.
    phi = i3dvo_plane_angle(heading, binding_obstacles[0])
    perpendicular = np.cross(plane_frame(heading) @ plane_normal(phi), heading)
    norm = float(np.linalg.norm(perpendicular))
    if norm == 0.0:
        # The plane contains no direction orthogonal to the heading: degenerate,
        # and reported as such rather than silently resolved.
        return Choice(v_own, True, False, 0.0, len(binding_obstacles))
    perpendicular = perpendicular / norm

    directions = (np.cos(_TURNS)[:, None] * heading
                  + np.sin(_TURNS)[:, None] * perpendicular)

    for gain in speed_gains:
        shell = gain * speed
        clear = ~blocked_mask(obstacles, shell * directions)
        if restrict_upward:
            clear &= directions[:, 2] <= 0.0
        if not clear.any():
            continue

        index = int(np.flatnonzero(clear)[np.argmin(np.abs(_TURNS)[clear])])
        refined = _refine(_TURNS[index], heading, perpendicular, shell,
                          obstacles, restrict_upward)
        direction = np.cos(refined) * heading + np.sin(refined) * perpendicular

        return Choice(shell * direction, True, True, abs(refined),
                      len(binding_obstacles), gain)

    return Choice(v_own, True, False, 0.0, len(binding_obstacles))
