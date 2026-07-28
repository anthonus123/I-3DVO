"""The Chapter 2 form of the avoidance law, ported from `velocity_obstacle.m`.

WHY THIS EXISTS ALONGSIDE `i3dvo.avoidance`
-------------------------------------------
There are two members of the I-3DVO family, and they are not the same code:

* `i3dvo.avoidance` reproduces **what flew** in August 2021. It is validated
  bit-exactly against 47 recorded runs. Its code path is deliberately
  unconditioned -- no variant flags -- so that reproduction cannot rot.
* This module reproduces **what produced Table 2.2**, which is the Matlab
  implementation. It predates the flight code and differs from it in nine
  places (M1-M9 below), several of which are not clean on/off switches. Seven
  of the nine are reproduced faithfully; **M4 and M7 are not** -- in those two
  the archived Matlab contradicts the thesis's own published numbers, and the
  evidence is set out at each one.

Everything the two share is imported from `i3dvo` and is *not* rewritten here:
the collision cone, the intruder-velocity buffer, the conic-section sampling
(Eqs 2.13/2.14 with the thesis's two corrections to Jenie [27]), the ellipse
turn search, the discriminant, and the bounding-line construction. Only the
genuinely divergent policy lives below. Do not "consolidate" these two modules
into one with flags -- that was considered and rejected, because it puts the
Chapter 2 path inside the module whose golden reproduction is the repo's
strongest claim.

MATLAB-VS-FLOWN DIVERGENCES (Chapter 2 behaviour, tagged Mn)
-----------------------------------------------------------
M1  Imminence adds a third condition, `dot(v_int, D_oi) < 0` (the intruder must
    be closing), and rounds both cosines to 3 decimals before comparing.
    `i3dvo.is_collision_imminent` has neither.
M2  Plane selection. The 3DVO baseline brute-forces twelve candidate planes and
    keeps the escape velocity most aligned with the current one; I-3DVO uses the
    Eq (2.24) optimal plane. This is contribution 1 of the thesis.
M3  Ellipse turn selection is *alive* here: smallest |turn|, with a 0.1 rad
    dead-band. In the flown code the same selector was computed and then
    unconditionally overwritten with "always climb" (divergence D2).
M4  In the hyperbolic/V-shaped branch the archived Matlab's first pass returns
    a raw `1.1 * |atan2(...)|`, applying the Eq (2.32) heuristic only on the
    speed-up retries. Not reproduced: it emits turns below Eq (2.32)'s own
    45 degree floor and collides where Table 2.2 reports zero. Evidence in
    `_turns_from_bounding_lines_ch2`.
M5  The speed-up gain `k` is computed for both methods but applied to the
    commanded speed only by I-3DVO. The baseline therefore exits the loop
    holding a turn angle solved at `k * speed` while commanding `speed`.
M6  The hyperbola's asymptote slopes come from `line1`/`line2` in source order,
    with no max/min ordering, and fall back to +-pi/2 when the asymptotes are
    complex. We keep `i3dvo`'s max/min ordering -- see `_hyperbola_lines`.
M7  The archived `twelve_planes` neither restricts the candidates to elliptical
    sections (Section 2.1.2) nor indexes its own filtered maximum correctly.
    Neither behaviour is reproduced; the thesis text is followed instead, on
    quantitative evidence set out in `_twelve_planes`. This is the one place
    where this module departs from the archived Matlab rather than from the
    flight code.
M8  In the V-shaped (PLANE) branch the line-of-sight angle is measured against
    the fixed inertial axis `[1,0,0]`, not against the ownship's current
    heading. The flown code normalises `v_own` instead. Reproduced here -- see
    `_plane_lines`.
M9  The conic section is sampled on `beta = linspace(-pi, pi, 100)` in the
    hyperbolic branch and `linspace(0, 2*pi, 100)` in the elliptical one, and
    both use the sign convention `i3dvo` applies only to its hyperbolic branch.
    The flown ellipse formula is the Matlab one with `beta` shifted by pi, so it
    traces the same curve on a grid offset by half a step. We reuse `i3dvo`'s
    sampler: the curve is identical, only the 100 sample positions along it
    move, and that shifts turn angles at the 1e-3 rad level.

D14 (the NaN-command bug fixed rather than reproduced in `i3dvo`) is reachable
here too, and is handled the same way: degrade to "no escape found", flag it on
the Solution, and let the caller count it. Matlab did something different and
worse -- a negative discriminant there yields a *complex* square root, so the
turn angle, the rotation matrix and the commanded velocity all silently go
complex. That is not reproduced. `run_mc` reports how often it fires.
"""

import numpy as np

# The underscore-prefixed imports are the geometry the two implementations
# provably share. They are imported rather than copied so that a fix to the
# shared geometry reaches both; the policy that differs is written out below.
from i3dvo.avoidance import (ELLIPSE, HYPERBOLA, PLANE, Solution,
                             _bounding_lines_hyperbola, _conic_curve,
                             _discriminant, _ellipse_turns, _heuristic,
                             _turn_circle, classify_conic, optimal_plane,
                             plane_normal)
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

    Matlab solved for the two asymptote parameters twice: once in closed form
    (`t1`/`t2`, which its own comments call "produces wrong outputs") and once
    as a page-long `exp(...*1i)` expression from the symbolic toolbox, and used
    the latter. The closed form is wrong only because it takes `atan(C/B)`,
    losing the quadrant; `i3dvo` uses `arctan2(C, B)`, which fixes exactly that
    defect and is what the flight code used. We reuse it rather than transcribe
    5000-character symbolic expressions that cannot be checked by eye.

    Matlab's `imag(abs(aa)) < 1e-2` guard -- complex asymptotes mean no real
    solution -- appears here as a finiteness check with the same +-pi/2 fallback.
    """
    with np.errstate(invalid="ignore"):
        m_upper, m_lower, px, py = _bounding_lines_hyperbola(
            c, phi, v_int, beta, vx, vy)

    # px, py come from the same call and must be checked too: a NaN apex would
    # make every `_discriminant` comparison False, silently taking the k = 1
    # path as though a solution had been found.
    if not np.all(np.isfinite([m_upper, m_lower, px, py])):
        return np.pi / 2, -np.pi / 2, px, py

    return m_upper, m_lower, px, py


def _plane_lines(c, phi, x_own, x_int, v_int):
    """Bounding lines when the VO apex lies on the avoidance plane (V-shape).

    Divergence M8: the line-of-sight angle is measured against the fixed
    inertial axis `[1, 0, 0]`, not the ownship's current heading. That is exact
    only while the ownship still flies along +x, which is true at the moment of
    first engagement in every Chapter 2 encounter and progressively less true
    afterwards. The flown code normalised `v_own` here instead.
    """
    u = np.asarray(x_int, dtype=float) - np.asarray(x_own, dtype=float)
    u = u / np.linalg.norm(u)

    sign_u = np.sign(Rx(phi) @ u)[1]
    angle_u = np.arccos(u[0]) * sign_u

    m_upper = np.tan(angle_u - c.alpha_vo)
    m_lower = np.tan(angle_u + c.alpha_vo)

    v_int_plane = Rx(phi) @ v_int
    return m_upper, m_lower, v_int_plane[0], v_int_plane[1]


def _line_circle_turn_ch2(m, px, py, speed):
    """Intersect a bounding line with the turn circle. Eqs (2.26)-(2.29).

    Matlab used `atan2` on the first pass and plain `atan` inside the speed-up
    loop; the callers below apply whichever that pass used. The `1.1` is M4.
    """
    root = np.sqrt(_discriminant(m, px, py, speed))

    sol_x = np.array([
        ((py + m * root - m * px) / (m ** 2 + 1) - py + m * px) / m,
        -(py - m * px + (m * root - py + m * px) / (m ** 2 + 1)) / m,
    ])
    sol_y = np.array([
        (py + m * root - m * px) / (m ** 2 + 1),
        -(m * root - py + m * px) / (m ** 2 + 1),
    ])

    i = np.argmax(sol_x)
    return sol_x[i], sol_y[i]


def _turns_from_bounding_lines_ch2(m_upper, m_lower, px, py, speed, params):
    """Turn angles for hyperbolic / V-shaped sections, growing the speed if needed.

    Section 2.2.2: a negative discriminant means no pure turn escapes the
    obstacle, so scale the speed by an integer gain until one does.

    Divergence M4 (NOT reproduced -- see below): the archived Matlab applies the
    Eq (2.32) heuristic only from the *second* pass onward, returning a raw
    `1.1 * |atan2(...)|` on the first. That cannot be what produced Table 2.2:

      * Section 2.2.2 introduces Eq (2.32) as *the* turn angle, replacing
        Eq (2.31), and Algorithm 1 calls for it in the hyperbolic branch too;
      * it puts a hard 45 degree floor on any turn I-3DVO commands, which the
        thesis states in Section 4.3.2 when calling I-3DVO over-conservative.
        The raw first pass emits 5-45 degree turns, which that floor forbids;
      * measured here, the raw first pass collides in 8 of 30 encounters at
        d_sens = 4 m -- every one of them in this branch -- against the 0 of 500
        that Table 2.2 reports. Applying the heuristic on the first pass removes
        them.

    The `1.1` factor is kept: it is in the archived Matlab, it appears nowhere
    in the thesis, and the flight code carried a similar `1.3` that was deleted
    the day after the flight campaign. It is a tuning fudge, and it is small
    enough not to decide any of the above.
    """
    if _discriminant(m_upper, px, py, speed) >= 0:
        sx, sy = _line_circle_turn_ch2(m_upper, px, py, speed)
        turn_upper = _heuristic(FIRST_PASS_GAIN * abs(np.arctan2(sy, sx)))
    else:
        turn_upper = np.pi

    if _discriminant(m_lower, px, py, speed) >= 0:
        sx, sy = _line_circle_turn_ch2(m_lower, px, py, speed)
        turn_lower = _heuristic(-FIRST_PASS_GAIN * abs(np.arctan2(sy, sx)))
    else:
        turn_lower = -np.pi

    k = 1
    while (_discriminant(m_upper, px, py, k * speed) < 0
           or abs(turn_upper) > np.pi / 2 or abs(turn_lower) > np.pi / 2):
        k += 1
        if k > params.max_gain:
            # Divergence D10: the Matlab loop had no cap.
            break

        # NaN here is divergence D14: when only one of the two lines has a
        # negative discriminant, its sqrt is NaN, every comparison against NaN
        # is False, and the loop exits believing it succeeded. Matlab produced a
        # complex number instead and carried it into the commanded velocity.
        # `escape_velocity_ch2` catches the non-finite result and degrades.
        with np.errstate(invalid="ignore"):
            sx, sy = _line_circle_turn_ch2(m_upper, px, py, k * speed)
            turn_upper = _heuristic(FIRST_PASS_GAIN * abs(np.arctan(sy / sx)))

            sx, sy = _line_circle_turn_ch2(m_lower, px, py, k * speed)
            turn_lower = _heuristic(-FIRST_PASS_GAIN * abs(np.arctan(sy / sx)))

    return turn_upper, turn_lower, k


def _select_ellipse_turn(turn_upper, turn_lower):
    """Matlab's ellipse turn selection (M3): smallest turn, 0.1 rad dead-band.

    A turn magnitude below the dead-band means the Eq (2.32) heuristic has been
    driven to its limit -- the raw escape needed nearly 90 degrees -- so that
    side is treated as unavailable and the other one is taken.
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
    xcircle, ycircle = _turn_circle(speed, params.n_vertices)
    conic = classify_conic(phi, v_int, D_vo, d_vo, c.alpha_vo)

    if conic == PLANE:
        m_upper, m_lower, px, py = _plane_lines(c, phi, x_own, x_int, v_int)
        turn_upper, turn_lower, k = _turns_from_bounding_lines_ch2(
            m_upper, m_lower, px, py, speed, params)
        turn_angle = turn_upper if abs(turn_upper) <= abs(turn_lower) else turn_lower

    elif conic == HYPERBOLA:
        beta, vx, vy = _conic_curve(c, phi, v_int, params.n_vertices, True)
        m_upper, m_lower, px, py = _hyperbola_lines(c, phi, v_int, beta, vx, vy)
        turn_upper, turn_lower, k = _turns_from_bounding_lines_ch2(
            m_upper, m_lower, px, py, speed, params)
        turn_angle = turn_upper if abs(turn_upper) <= abs(turn_lower) else turn_lower

    else:
        _, vx, vy = _conic_curve(c, phi, v_int, params.n_vertices, False)
        turn_upper, turn_lower = _ellipse_turns(vx, vy, xcircle, ycircle,
                                                params.n_vertices)
        turn_angle = _select_ellipse_turn(turn_upper, turn_lower)
        k = 1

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

    Twelve candidate planes at phi = 0, pi/12, ... 11*pi/12. Section 2.1.2:
    only planes cutting an **elliptical** section are retained, because a
    V-shaped or hyperbolic section means the escape manoeuvre happens in or near
    the intruder's own plane of motion. Among those, take the smallest turn --
    which, since every candidate returns a velocity of the same magnitude here,
    is the same thing as the largest `dot(v_target, v_own)` that Matlab
    maximised. Section 2.4.1 adds hyperbolic sections to this baseline so it
    does not simply fail under short sensing, where no elliptical candidate
    exists; that is the `pool = solutions` fallback below.

    DEPARTURE FROM THE ARCHIVED `twelve_planes` (recorded, not accidental).
    `velocity_obstacle.m` maximises over all twelve planes with no elliptical
    filter. That cannot be the code that produced the thesis's numbers:

      * planes within `alpha_vo` of containing the cone axis cut a V of
        half-angle `alpha_vo`, so at d_sens = 10 m they escape with an ~8 deg
        turn and always win an unfiltered maximum;
      * Section 2.4.2 / Figure 2.10 require the baseline's turn angle to sit
        within ~0.1 rad of the optimal plane's. Measured here, elliptical-only
        selection agrees to 0.00 rad; unfiltered disagrees by ~0.9 rad;
      * Table 2.2 requires 0 collisions for 3DVO-Dyn-Own at d_sens >= 6 m.
        Measured here, elliptical-only gives that; unfiltered does not.

    This is the same situation CLAUDE.md already records for the flight code's
    buffer constant: the archived script is *near* what produced the published
    results, not identical to it. The thesis text is followed where the two
    disagree, and the disagreement is stated rather than smoothed over.

    Matlab's `[~, idx] = max(dot_list(abs(dot_list) > 1e-2))` also indexes the
    unfiltered list with an index into the filtered one, so it selects the wrong
    plane whenever any candidate is near-orthogonal to the current velocity.
    That defect is not reproduced either -- having already departed from this
    function's selection rule on the evidence above, carrying its indexing bug
    forward would be superstition rather than fidelity.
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
    """One avoidance query in the Chapter 2 (Matlab) formulation.

    `method` selects the plane search: `METHOD_TWELVE` is the 3DVO baseline of
    Jenie [27], `METHOD_OPTIMAL` is this thesis's I-3DVO. All vectors are in the
    NED inertial frame.

    Returns a `Solution`. When no collision is imminent, `engaged` is False and
    `v_target` is the ownship's current velocity -- which is what Matlab
    returned, and differs from `i3dvo.escape_velocity`'s "hold the previous
    target". Under the 1e-5 re-planning gate in `sim.integrator` the two are
    equal to within that tolerance.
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
