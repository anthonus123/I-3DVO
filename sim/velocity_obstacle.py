"""The Chapter 2 form of the avoidance law, ported from `velocity_obstacle.m`.

This is what produced Table 2.2. `i3dvo.avoidance` is what *flew*; the two are
genuinely different code and must not be merged behind flags -- that would put
the Chapter 2 path inside the module whose 47-run golden reproduction is the
repo's strongest claim. Everything they share is imported from `i3dvo`, never
copied; only the divergent policy is written out below.

Nine divergences from the flown code, tagged `Mn` (CLAUDE.md points here as
their home). Seven are reproduced; M4 and M7 are not, because there the
archived Matlab contradicts the thesis's own published numbers.

M1  Imminence also requires `dot(v_int, D_oi) < 0`, and rounds both cosines to
    3 decimals. `i3dvo.is_collision_imminent` does neither.
M2  Plane search: twelve brute-forced candidates (baseline) vs the Eq (2.24)
    optimal plane (I-3DVO). Contribution 1 of the thesis.
M3  Ellipse turn selection is alive here -- smallest |turn|, 0.1 rad dead-band.
    The flown code computed it and then always climbed instead (D2).
M4  NOT reproduced. Matlab applies Eq (2.32) only from the second pass; see
    `_turns_from_bounding_lines_ch2`.
M5  The speed-up gain `k` is computed by both methods, applied only by I-3DVO,
    so the baseline commands `speed` while holding a turn solved at `k*speed`.
M6  Asymptote slopes are unordered in Matlab and fall back to +-pi/2 when
    complex; we keep `i3dvo`'s max/min ordering. See `_hyperbola_lines`.
M7  NOT reproduced. The archived `twelve_planes` drops Section 2.1.2's
    elliptical filter and misindexes its own maximum; see `_twelve_planes`.
M8  The V-shape line-of-sight angle is measured against inertial `[1,0,0]`, not
    the ownship heading. Reproduced. See `_plane_lines`.
M9  Matlab samples `beta` on a grid offset by half a step from `i3dvo`'s. Same
    curve; shifts turn angles at the 1e-3 rad level.

D14 (the NaN-command bug) is reachable here too and degrades the same way.
Matlab was worse -- a negative discriminant gave a *complex* root that flowed
silently into the commanded velocity. Not reproduced; `run_mc` counts it.
"""

import numpy as np

# This is the shared geometry the two implementations provably have in common.
# It is imported rather than copied so a fix reaches both; only the policy that
# differs is written out below.
from i3dvo.avoidance import (ELLIPSE, PLANE, Solution,
                             classify_conic, conic_curve, discriminant,
                             dynamics_heuristic, ellipse_turns,
                             hyperbola_bounding_lines, line_circle_intersection,
                             optimal_plane, plane_normal, turn_circle)
from i3dvo.geometry import Rx, cpm
from i3dvo.velocity_obstacle import buffer_velocity, cone

METHOD_TWELVE = "twelve"    # Jenie [27] baseline -> the "3DVO-*-Own" columns
METHOD_OPTIMAL = "optimal"  # thesis contribution -> the "I-3DVO-Dyn-Own" column

N_PLANES = 12
DEAD_BAND = 0.1     # rad, the ellipse turn-selection dead-band (M3)
FIRST_PASS_GAIN = 1.1


def _round3(x):
    """Matlab `round(x*1000)/1000`: half away from zero, not numpy's half-even."""
    return np.sign(x) * np.floor(np.abs(x) * 1000 + 0.5) / 1000


def is_collision_imminent_ch2(x_own, x_int, v_own, v_int, alpha_vo, d_oi, d_sens):
    """Matlab `collision_detector`. Divergence M1 against the flown form."""
    D_oi = np.asarray(x_int, dtype=float) - np.asarray(x_own, dtype=float)
    v_rel = np.asarray(v_own, dtype=float) - np.asarray(v_int, dtype=float)

    c_theta = np.dot(v_rel, D_oi) / (np.linalg.norm(v_rel) * d_oi)

    return bool(abs(_round3(c_theta)) > abs(_round3(np.cos(alpha_vo)))
                and d_oi < d_sens
                and np.dot(v_int, D_oi) < 0)


def _hyperbola_lines(c, phi, v_int, beta, vx, vy):
    """Asymptote slopes for a hyperbolic section, with the M6 fallback.

    Matlab's own closed form loses the quadrant (`atan(C/B)`); `i3dvo` uses
    `arctan2(C, B)`, which is both the fix and what flew, so we reuse it rather
    than transcribe its unreadable symbolic-toolbox alternative. Matlab's
    complex-asymptote guard becomes the finiteness check below.
    """
    with np.errstate(invalid="ignore"):
        m_upper, m_lower, px, py = hyperbola_bounding_lines(
            c, phi, v_int, beta, vx, vy)

    # px, py must be checked too: a NaN apex makes every `discriminant`
    # comparison False, silently taking the k = 1 path as if it had solved.
    if not np.all(np.isfinite([m_upper, m_lower, px, py])):
        return np.pi / 2, -np.pi / 2, px, py

    return m_upper, m_lower, px, py


def _plane_lines(c, phi, x_own, x_int, v_int):
    """Bounding lines when the VO apex lies on the avoidance plane (V-shape).

    Divergence M8: the line-of-sight angle is measured against inertial
    `[1, 0, 0]`, not the ownship heading -- exact only while it still flies
    along +x, i.e. at first engagement and progressively less so after.
    """
    u = np.asarray(x_int, dtype=float) - np.asarray(x_own, dtype=float)
    u = u / np.linalg.norm(u)

    sign_u = np.sign(Rx(phi) @ u)[1]
    angle_u = np.arccos(u[0]) * sign_u

    m_upper = np.tan(angle_u - c.alpha_vo)
    m_lower = np.tan(angle_u + c.alpha_vo)

    v_int_plane = Rx(phi) @ v_int
    return m_upper, m_lower, v_int_plane[0], v_int_plane[1]


def _turns_from_bounding_lines_ch2(m_upper, m_lower, px, py, speed, params):
    """Turn angles for hyperbolic / V-shaped sections, growing the speed if needed.

    Section 2.2.2: a negative discriminant means no pure turn escapes, so scale
    the speed by an integer gain until one does. `atan2` on the first pass and
    plain `atan` on the retries is Matlab's own inconsistency, reproduced --
    the Chapter 2 counterpart of D8b.

    Divergence M4, NOT reproduced: Matlab applies Eq (2.32) only from the second
    pass, and its raw first pass emits turns below Eq (2.32)'s own 45 deg floor
    and collides where Table 2.2 reports zero. Evidence in CLAUDE.md. The `1.1`
    is kept -- an undocumented tuning fudge, too small to decide any of that.
    """
    if discriminant(m_upper, px, py, speed) >= 0:
        sx, sy = line_circle_intersection(m_upper, px, py, speed)
        turn_upper = dynamics_heuristic(FIRST_PASS_GAIN * abs(np.arctan2(sy, sx)))
    else:
        turn_upper = np.pi

    if discriminant(m_lower, px, py, speed) >= 0:
        sx, sy = line_circle_intersection(m_lower, px, py, speed)
        turn_lower = dynamics_heuristic(-FIRST_PASS_GAIN * abs(np.arctan2(sy, sx)))
    else:
        turn_lower = -np.pi

    k = 1
    while (discriminant(m_upper, px, py, k * speed) < 0
           or abs(turn_upper) > np.pi / 2 or abs(turn_lower) > np.pi / 2):
        k += 1
        if k > params.max_gain:
            # Divergence D10: the Matlab loop had no cap.
            break

        # D14: one negative discriminant gives a NaN turn, every comparison
        # against NaN is False, and the loop exits believing it succeeded.
        # `escape_velocity_ch2` catches the non-finite result and degrades.
        with np.errstate(invalid="ignore"):
            sx, sy = line_circle_intersection(m_upper, px, py, k * speed)
            turn_upper = dynamics_heuristic(FIRST_PASS_GAIN * abs(np.arctan(sy / sx)))

            sx, sy = line_circle_intersection(m_lower, px, py, k * speed)
            turn_lower = dynamics_heuristic(-FIRST_PASS_GAIN * abs(np.arctan(sy / sx)))

    return turn_upper, turn_lower, k


def _select_ellipse_turn(turn_upper, turn_lower):
    """Matlab's ellipse turn selection (M3): smallest turn, 0.1 rad dead-band.

    Below the dead-band the Eq (2.32) heuristic has hit its limit (the raw
    escape needed ~90 deg), so that side counts as unavailable.
    """
    if abs(turn_lower) < DEAD_BAND and abs(turn_upper) > DEAD_BAND:
        return turn_upper
    if abs(turn_lower) > DEAD_BAND and abs(turn_upper) < DEAD_BAND:
        return turn_lower
    if abs(turn_lower) < DEAD_BAND and abs(turn_upper) < DEAD_BAND:
        return 0.0
    return turn_upper if abs(turn_upper) <= abs(turn_lower) else turn_lower


def _compute_vr(c, phi, x_own, v_own, x_int, v_int, D_vo, d_vo, params, apply_gain):
    """Matlab `compute_vr`: one candidate plane -> one escape velocity.

    `apply_gain` is M5: the speed-up gain `k` is computed either way, but only
    I-3DVO multiplies the commanded speed by it. The baseline exits holding a
    turn angle that was solved for `k * speed` while it commands `speed` -- that
    mismatch is intrinsic to the comparison Table 2.2 reports, not a port bug.
    """
    speed = np.linalg.norm(v_own)
    xcircle, ycircle = turn_circle(speed, params.n_vertices)
    conic = classify_conic(phi, v_int, D_vo, d_vo, c.alpha_vo)

    if conic == ELLIPSE:
        _, vx, vy = conic_curve(c, phi, v_int, params.n_vertices, False)
        turn_upper, turn_lower = ellipse_turns(vx, vy, xcircle, ycircle,
                                               params.n_vertices)
        turn_angle = _select_ellipse_turn(turn_upper, turn_lower)
        k = 1

    else:
        # PLANE and HYPERBOLA both reduce to two bounding lines, and both take
        # the smaller turn with no dead-band -- the Eq (2.32) heuristic has
        # already been applied to each, so neither can be spuriously small.
        if conic == PLANE:
            lines = _plane_lines(c, phi, x_own, x_int, v_int)
        else:
            beta, vx, vy = conic_curve(c, phi, v_int, params.n_vertices, True)
            lines = _hyperbola_lines(c, phi, v_int, beta, vx, vy)

        turn_upper, turn_lower, k = _turns_from_bounding_lines_ch2(
            *lines, speed, params)
        turn_angle = turn_upper if abs(turn_upper) <= abs(turn_lower) else turn_lower

    n = plane_normal(phi)
    e = n.reshape(3, 1)
    R = (e @ e.T + np.cos(turn_angle) * (np.identity(3) - e @ e.T)
         + np.sin(turn_angle) * cpm(n))

    v_target = R @ v_own
    if apply_gain:
        v_target = k * v_target

    solution = Solution(v_target=v_target, engaged=True, conic=conic, phi=phi,
                        turn_upper=turn_upper, turn_lower=turn_lower,
                        turn_angle=turn_angle, gain=k)

    if not np.all(np.isfinite(v_target)):
        solution.v_target = np.asarray(v_own, dtype=float)
        solution.engaged = False
        solution.degenerate = True

    return solution


def _twelve_planes(c, x_own, v_own, x_int, v_int, D_vo, d_vo, params):
    """Matlab `twelve_planes`: the Jenie [27] baseline plane search.

    Twelve planes at phi = 0, pi/12, ... 11*pi/12 -- the same set as Section
    2.1.2's -pi/2 to pi/2, since `plane_normal(phi)` and `plane_normal(phi+pi)`
    differ only in sign. Section 2.1.2 keeps only elliptical sections, then the
    smallest turn -- equivalently the largest `dot(v_target, v_own)`, as every
    candidate here has the same speed. Section 2.4.1 falls back to all
    solutions under short sensing, where no elliptical candidate exists.

    Divergence M7, NOT reproduced: the archived `twelve_planes` drops that
    elliptical filter and misindexes its own maximum. Unfiltered, a plane nearly
    containing the cone axis always wins with an ~8 deg turn, which contradicts
    both Figure 2.10 and Table 2.2. Evidence in CLAUDE.md.
    """
    solutions = []
    for i in range(N_PLANES):
        phi = i * np.pi / N_PLANES
        solutions.append(_compute_vr(c, phi, x_own, v_own, x_int, v_int,
                                     D_vo, d_vo, params, apply_gain=False))

    elliptical = [s for s in solutions if s.conic == ELLIPSE and not s.degenerate]
    pool = elliptical if elliptical else [s for s in solutions if not s.degenerate]
    if not pool:
        return Solution(v_target=np.asarray(v_own, dtype=float), engaged=False)

    dots = np.array([np.dot(s.v_target, v_own) for s in pool])
    keep = np.flatnonzero(np.abs(dots) > 1e-2)
    if keep.size == 0:
        return Solution(v_target=np.asarray(v_own, dtype=float), engaged=False)

    return pool[int(keep[np.argmax(dots[keep])])]


def escape_velocity_ch2(x_own, v_own, x_int, v_int, params, method=METHOD_OPTIMAL):
    """One avoidance query in the Chapter 2 (Matlab) formulation, NED inertial.

    `method` picks the plane search: `METHOD_TWELVE` is the Jenie [27] baseline,
    `METHOD_OPTIMAL` this thesis's I-3DVO. Not engaged -> `v_target` is the
    current velocity, as Matlab returned (`i3dvo` holds the previous target
    instead; under the 1e-5 re-plan gate the two agree to that tolerance).
    """
    x_own = np.asarray(x_own, dtype=float)
    v_own = np.asarray(v_own, dtype=float)
    x_int = np.asarray(x_int, dtype=float)
    v_int = np.asarray(v_int, dtype=float)

    c = cone(x_own, x_int, params)
    v_int_buffered, D_vo, d_vo = buffer_velocity(c, v_int, params)

    if not is_collision_imminent_ch2(x_own, x_int, v_own, v_int_buffered,
                                     c.alpha_vo, c.d_oi, params.d_sens):
        return Solution(v_target=v_own, engaged=False)

    if method == METHOD_TWELVE:
        return _twelve_planes(c, x_own, v_own, x_int, v_int_buffered,
                              D_vo, d_vo, params)

    phi = optimal_plane(c.theta, c.psi)
    return _compute_vr(c, phi, x_own, v_own, x_int, v_int_buffered,
                       D_vo, d_vo, params, apply_gain=True)
