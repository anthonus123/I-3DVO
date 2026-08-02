"""The escape from a union of velocity obstacles, exact in azimuth.

Direction A of `paper/DIRECTIONS.md`. `multi/policy.py` finds the minimum-turn
speed-preserving escape by testing a 4096-point lattice on the sphere, so its
answer is quantised at about 1.8 degrees and refined along one great circle.
This module replaces the azimuth half of that search with closed-form arc
endpoints, leaving discretisation only in the turn angle.

## Why the azimuth dimension is exactly solvable

Fix a turn angle `theta` from the current heading `u_hat` and complete an
orthonormal frame `(u_hat, e1, e2)`. Every candidate direction at that turn
angle is

    u(phi) = cos(theta) u_hat + sin(theta) (cos(phi) e1 + sin(phi) e2)

and at fixed speed `s` the velocity relative to obstacle `j` is

    w(phi) = s u(phi) - v_j = P + Q cos(phi) + R sin(phi)

with `P = s cos(theta) u_hat - v_j`, `Q = s sin(theta) e1`, `R = s sin(theta) e2`.
Because `|Q| = |R| = s sin(theta)` and `Q . R = 0`, **both** quantities the cone
test needs are affine in `(cos phi, sin phi)`:

    g(phi) = w . a = p + q cos(phi) + r sin(phi)
    h(phi) = |w|^2 = m + 2u cos(phi) + 2n sin(phi)

where `m = |P|^2 + s^2 sin^2(theta)` -- the cross term that would otherwise
appear vanishes for exactly that reason. The obstacle boundary is
`g^2 = cos^2(alpha) h`, a degree-two trigonometric polynomial, so under
`t = tan(phi/2)` it becomes a **real quartic** with closed-form roots. Each
obstacle therefore blocks a union of arcs whose endpoints are known exactly,
rather than sampled.

`t = tan(phi/2)` cannot represent `phi = pi`, so that point is tested directly
and inserted as a breakpoint when it is a root. Nothing else about the
parameterisation is approximate.

## What this is and is not

It is exact in azimuth and **discrete in `theta`**, and that distinction is not
cosmetic -- see `THETA_STEPS`, where it is what let a lattice beat this solver
until the scan was refined. `DIRECTIONS.md` §1 sets two kill conditions for the
direction and this module is written so both can be measured rather than
argued: `tests/test_exact.py` checks the arcs against dense sampling and
against `multi.policy.select` at a much finer lattice, and `experiment_exact`
reports the runtime honestly against the lattice it would replace. **The
runtime condition is the one at risk**, and refining the `theta` scan to make
the accuracy condition pass made it worse, which the module says rather than
hiding behind an accuracy number.
"""

import numpy as np

from .obstacle import any_contains
from .policy import Choice, _slerp

# Roots closer together than this in `t` are treated as one breakpoint. Well
# below the angular tolerance anything downstream cares about.
ROOT_TOLERANCE = 1e-9

# Steps of the outer turn-angle scan over `[0, pi]`. **Measured, not chosen.**
# Feasibility is not monotone in `theta`: a clear window can open and close
# again within a degree, and a scan that steps over one returns the next
# window's turn angle instead. At 180 steps (1 deg) that happened in 7 of 120
# random `N = 4` encounters, costing 1.1 to 2.4 degrees -- which is how the
# 65536-point lattice was able to beat an "exact" solver, and it was the
# lattice that was right. 720 steps (0.25 deg) fixes every one of those cases,
# and 2880 reproduces 720 exactly, so the scan has converged here rather than
# merely improved. This is the discretisation `DIRECTIONS.md` §1 named as the
# remaining work -- exact event enumeration in `theta` would remove it -- and
# it is also what makes the runtime condition hard, since the cost is linear
# in this number.
THETA_STEPS = 720


def frame(heading):
    """An orthonormal `(e1, e2)` spanning the plane perpendicular to `heading`."""
    reference = np.array([0.0, 0.0, 1.0])
    if abs(float(heading @ reference)) > 0.9:
        reference = np.array([0.0, 1.0, 0.0])

    e1 = np.cross(heading, reference)
    e1 /= np.linalg.norm(e1)

    return e1, np.cross(heading, e1)


def _coefficients(obstacle, heading, e1, e2, speed, theta):
    """The quartic in `t = tan(phi/2)`, plus the affine forms it came from.

    Returns `(quartic, p, q, r, k, m, u, n)`. The affine forms are handed back
    because the interval classification needs the *signed* test `g > 0` as well
    as the boundary, and recomputing them would be the same arithmetic twice.
    """
    axis = obstacle.direction
    P = speed * np.cos(theta) * heading - obstacle.velocity
    Q = speed * np.sin(theta) * e1
    R = speed * np.sin(theta) * e2

    p, q, r = float(P @ axis), float(Q @ axis), float(R @ axis)
    k = float(np.cos(obstacle.alpha)) ** 2
    m = float(P @ P) + (speed * np.sin(theta)) ** 2
    u, n = float(P @ Q), float(P @ R)

    # g(phi) * (1 + t^2) = (p - q) t^2 + 2 r t + (p + q)
    a, b, c0 = p - q, 2.0 * r, p + q

    quartic = np.array([
        a * a - k * (m - 2.0 * u),                  # t^4
        2.0 * a * b - 4.0 * k * n,                  # t^3
        b * b + 2.0 * a * c0 - 2.0 * k * m,         # t^2
        2.0 * b * c0 - 4.0 * k * n,                 # t^1
        c0 * c0 - k * (m + 2.0 * u),                # t^0
    ])

    return quartic, p, q, r, k, m, u, n


def _blocked_at(phi, p, q, r, k, m, u, n):
    """Is the direction at azimuth `phi` inside this obstacle?

    The same signed test as `Obstacle.contains`, written on the affine forms:
    the relative velocity must be approaching (`g > 0`) and inside the cone
    (`g^2 > cos^2(alpha) h`).
    """
    cos_phi, sin_phi = np.cos(phi), np.sin(phi)
    g = p + q * cos_phi + r * sin_phi
    if g <= 0.0:
        return False

    h = m + 2.0 * u * cos_phi + 2.0 * n * sin_phi

    return g * g > k * h


def blocked_intervals(obstacle, heading, e1, e2, speed, theta):
    """The arcs of the turn circle this obstacle blocks, as `(start, end)` pairs.

    Exact: the endpoints are roots of the quartic above, not samples. Returns
    `[]` if the obstacle blocks nothing at this turn angle and `[(0, 2pi)]` if
    it blocks the whole circle.
    """
    quartic, p, q, r, k, m, u, n = _coefficients(
        obstacle, heading, e1, e2, speed, theta)

    # Breakpoints: the real roots in `t`, mapped to `phi`, plus `phi = pi`,
    # which `t` cannot reach and which is a boundary whenever the quartic's
    # leading coefficient vanishes.
    breakpoints = [0.0, 2.0 * np.pi]

    scale = float(np.max(np.abs(quartic)))
    if scale > 0.0:
        trimmed = np.trim_zeros(quartic / scale, "f")
        if len(trimmed) > 1:
            roots = np.roots(trimmed)
            real = roots[np.abs(roots.imag) < 1e-9].real
            for t in real:
                phi = 2.0 * np.arctan(t)
                breakpoints.append(phi if phi >= 0.0 else phi + 2.0 * np.pi)

    if abs(quartic[0]) <= ROOT_TOLERANCE * max(1.0, scale):
        breakpoints.append(np.pi)

    breakpoints = np.unique(np.round(np.sort(np.array(breakpoints)), 12))

    intervals = []
    for low, high in zip(breakpoints[:-1], breakpoints[1:]):
        if high - low < ROOT_TOLERANCE:
            continue
        if _blocked_at(0.5 * (low + high), p, q, r, k, m, u, n):
            intervals.append((float(low), float(high)))

    return _merge(intervals)


def _merge(intervals):
    """Union of `(start, end)` pairs on the line, sorted and coalesced."""
    if not intervals:
        return []

    ordered = sorted(intervals)
    merged = [list(ordered[0])]
    for low, high in ordered[1:]:
        if low <= merged[-1][1] + ROOT_TOLERANCE:
            merged[-1][1] = max(merged[-1][1], high)
        else:
            merged.append([low, high])

    return [(low, high) for low, high in merged]


def clear_azimuths(obstacles, heading, e1, e2, speed, theta):
    """The arcs of the turn circle no obstacle blocks. Exact.

    The complement of the union of every obstacle's blocked arcs. Empty means
    this turn angle has no escape at all, which is a real outcome and the
    caller must be able to see it.
    """
    blocked = []
    for obstacle in obstacles:
        blocked.extend(blocked_intervals(obstacle, heading, e1, e2, speed, theta))

    blocked = _merge(blocked)
    if not blocked:
        return [(0.0, 2.0 * np.pi)]

    clear, cursor = [], 0.0
    for low, high in blocked:
        if low - cursor > ROOT_TOLERANCE:
            clear.append((cursor, low))
        cursor = max(cursor, high)
    if 2.0 * np.pi - cursor > ROOT_TOLERANCE:
        clear.append((cursor, 2.0 * np.pi))

    return clear


def direction_at(heading, e1, e2, theta, phi):
    """The unit direction at turn angle `theta` and azimuth `phi`."""
    return (np.cos(theta) * heading
            + np.sin(theta) * (np.cos(phi) * e1 + np.sin(phi) * e2))


def select_exact(v_own, obstacles, theta_steps=THETA_STEPS, refine_steps=24):
    """Minimum-turn escape, exact in azimuth and scanned in turn angle.

    Interface-compatible with `multi.policy.select` so the two can be swapped in
    any experiment, and it returns the same `Choice`. Only the search differs:
    where `select` tests 4096 fixed directions, this walks the turn angle
    outward and asks each circle -- in closed form -- whether any azimuth on it
    is clear, then bisects the last blocked and first clear turn angles.

    The speed ladder is deliberately **not** implemented here. It is a separate
    contribution and mixing it in would confound the comparison this module
    exists to make.
    """
    v_own = np.asarray(v_own, dtype=float)
    speed = float(np.linalg.norm(v_own))

    if speed == 0.0 or not obstacles:
        return Choice(v_own, False, True, 0.0, 0)

    binding = sum(1 for o in obstacles if o.contains(v_own))
    if binding == 0:
        return Choice(v_own, False, True, 0.0, 0)

    heading = v_own / speed
    e1, e2 = frame(heading)

    grid = np.linspace(0.0, np.pi, theta_steps + 1)[1:]
    for index, theta in enumerate(grid):
        clear = clear_azimuths(obstacles, heading, e1, e2, speed, theta)
        if not clear:
            continue

        # Bisect between the last blocked turn angle and this one, keeping the
        # azimuth that was clear -- the arc moves continuously with `theta`, so
        # the same azimuth is the right one to follow inward.
        low = grid[index - 1] if index else 0.0
        phi = _widest_midpoint(clear)

        high = float(theta)
        for _ in range(refine_steps):
            middle = 0.5 * (low + high)
            found = clear_azimuths(obstacles, heading, e1, e2, speed, middle)
            if found:
                high, phi = middle, _widest_midpoint(found)
            else:
                low = middle

        return Choice(speed * direction_at(heading, e1, e2, high, phi),
                      True, True, float(high), binding)

    return Choice(v_own, True, False, 0.0, binding)


def _widest_midpoint(intervals):
    """The midpoint of the widest clear arc.

    Taking the widest rather than the first is what keeps the bisection stable:
    a sliver arc about to close would send the next iteration into a region
    that vanishes, and the search would stall against its own tolerance.
    """
    low, high = max(intervals, key=lambda pair: pair[1] - pair[0])

    return 0.5 * (low + high)
