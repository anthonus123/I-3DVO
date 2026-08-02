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

from .policy import Choice, select

# Roots closer together than this in `t` are treated as one breakpoint. Well
# below the angular tolerance anything downstream cares about.
ROOT_TOLERANCE = 1e-9

# Steps of the outer turn-angle scan over `[0, pi]`. **Measured, and the first
# measurement of it was wrong in an instructive way.**
#
# A 65536-point lattice initially beat this solver in 7 of 120 random `N = 4`
# encounters by 1.1 to 2.4 degrees. The obvious reading was that the outer scan
# was too coarse -- feasibility is not monotone in `theta`, so a 1-degree step
# can pass over a window that opens and closes inside it -- and raising the
# scan to 720 steps did fix every case. That reading was wrong. The real cause
# was the missing double roots described in `blocked_intervals`: some circles
# were reported fully blocked when they were not, so the scan walked past the
# true minimum for a reason that had nothing to do with its resolution. With
# the roots fixed, **180 steps and 720 give identical answers and neither is
# ever beaten by the fine lattice** (0.000 degrees worst case over 116 live
# conflicts, against the lattice's own 0.448 degree resolution).
#
# Kept at 180 because it is four times cheaper and measurably sufficient. The
# lesson is recorded rather than the false conclusion: an accuracy failure in a
# solver with two discretisations is not evidence about which one is at fault.
THETA_STEPS = 180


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
            # Scaled tolerance, NOT `imag == 0`. A *double* root -- the tangency
            # where a blocked arc opens or closes -- comes back from a companion
            # eigenvalue as a conjugate pair with a small imaginary part, and an
            # absolute 1e-9 test discards it. That is not an edge case here: an
            # intruder inside the protected zone has `alpha = pi/2`, so
            # `cos^2(alpha) = 0` and the quartic degenerates to a perfect
            # square in which *every* root is double. Dropping them all left the
            # whole circle classified from a single midpoint sample, and the
            # search returned velocities that were inside an obstacle. Found by
            # `select_verified` at N = 32 in dense traffic, 2026-08-02.
            tolerance = 1e-6 * np.maximum(1.0, np.abs(roots.real))
            for t in roots[np.abs(roots.imag) <= tolerance].real:
                phi = 2.0 * np.arctan(t)
                breakpoints.append(phi if phi >= 0.0 else phi + 2.0 * np.pi)

    # The approach test `g > 0` changes sign on its own, and `g` is affine in
    # `(cos phi, sin phi)`, so those crossings have a closed form too. They are
    # added explicitly rather than left to the quartic: `blocked` is the
    # conjunction of `g > 0` and the cone test, so a `g` sign change is a
    # boundary of the blocked set even where the quartic has no root, and
    # relying on the quartic alone to find it is what made the failure above
    # possible in the first place.
    amplitude = float(np.hypot(q, r))
    if amplitude > abs(p) and amplitude > 0.0:
        phase = float(np.arctan2(r, q))
        offset = float(np.arccos(np.clip(-p / amplitude, -1.0, 1.0)))
        for phi in (phase + offset, phase - offset):
            breakpoints.append(float(np.mod(phi, 2.0 * np.pi)))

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


def select_verified(v_own, obstacles, restrict_upward=False, speed_gains=(1.0,),
                    theta_steps=THETA_STEPS):
    """The lattice's speed with the exact test's certainty about *emptiness*.

    This is the practical algorithm the exactness result buys, and it exists
    because of an asymmetry rather than a preference. A lattice that reports
    **feasible** is right by construction: it tested a real direction and
    `policy._refine` bisects to another real one. A lattice that reports
    **infeasible** has only shown that none of its 4096 samples was clear --
    about 1.8 degrees apart -- which is not the same as the set being empty.

    That distinction is expensive in exactly one place. `policy.select` treats
    an empty feasible set as the trigger for the speed ladder, so a spurious
    empty set raises `k` and commands a speed increase the encounter never
    needed. `multi/policy.py` notes that a `k = 3` escape is a larger velocity
    change than a 90-degree constant-speed turn, so a false alarm here is a real
    manoeuvre, not a rounding error.

    So: run the lattice, and pay for the exact search **only on the rungs where
    the lattice found nothing** -- which is the rare case. The common case costs
    one vectorised lattice pass, exactly as before.

    With `speed_gains=(1.0,)` and a feasible encounter this returns
    `policy.select`'s own `Choice`, untouched. It can differ only where the
    lattice was about to give up.
    """
    v_own = np.asarray(v_own, dtype=float)
    speed = float(np.linalg.norm(v_own))

    if speed == 0.0 or not obstacles:
        return Choice(v_own, False, True, 0.0, 0)

    binding = sum(1 for o in obstacles if o.contains(v_own))
    if binding == 0:
        return Choice(v_own, False, True, 0.0, 0)

    for gain in speed_gains:
        cheap = select(gain * v_own, obstacles, restrict_upward=restrict_upward,
                       speed_gains=(1.0,))
        if cheap.feasible and cheap.engaged:
            return Choice(cheap.velocity, True, True, cheap.turn, binding, gain)

        # The lattice found nothing on this shell. Before raising `k`, ask the
        # question exactly. `restrict_upward` is not supported by the exact
        # search, so fall through to the next rung rather than answer a
        # different question than the caller asked.
        if restrict_upward:
            continue

        exact = select_exact(gain * v_own, obstacles, theta_steps=theta_steps)
        if exact.feasible and exact.engaged:
            return Choice(exact.velocity, True, True, exact.turn, binding, gain)

    return Choice(v_own, True, False, 0.0, binding)


def _widest_midpoint(intervals):
    """The midpoint of the widest clear arc.

    Taking the widest rather than the first is what keeps the bisection stable:
    a sliver arc about to close would send the next iteration into a region
    that vanishes, and the search would stall against its own tolerance.
    """
    low, high = max(intervals, key=lambda pair: pair[1] - pair[0])

    return 0.5 * (low + high)
