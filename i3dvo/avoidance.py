"""The I-3DVO avoidance law: optimal plane, conic section, escape velocity.

Thesis Chapter 2, Section 2.2. This is a faithful extraction of the implementation
that flew (`main_virtual_intruder2.py`), which is the version validated by the
25/27 flight tests. Where it disagrees with the thesis text, the flown behaviour
wins and the disagreement is tagged `divergence Dn` -- see CLAUDE.md.

The public functions below the `escape_velocity` entry point are the **shared
geometry**: the parts `sim.velocity_obstacle` (the Chapter 2 / Matlab member of
the family) provably has in common with this one, and imports rather than
copies. They are public because that sharing is a contract, not an accident --
changing a signature here changes Chapter 2's numbers too. The genuinely private
helpers (`_bounding_lines_plane`, `_line_circle_turn`,
`_turns_from_bounding_lines`) encode flown *policy* and are not shared.
"""

from dataclasses import dataclass, field

import numpy as np

from .geometry import Rx, cpm
from .velocity_obstacle import (Params, buffer_velocity, cone,
                                is_collision_imminent)

ELLIPSE, HYPERBOLA, PLANE = "ellipse", "hyperbola", "plane"


@dataclass
class Solution:
    """Result of one avoidance query, with the diagnostics the flight logs record."""

    v_target: np.ndarray
    engaged: bool                       # was the collision judged imminent?
    conic: str = ""                     # ELLIPSE | HYPERBOLA | PLANE
    phi: float = 0.0                    # optimal collision-avoidance plane angle
    turn_upper: float = 0.0
    turn_lower: float = 0.0
    turn_angle: float = 0.0             # the one actually applied
    gain: int = 1                       # speed-up gain k
    degenerate: bool = False            # solver produced a non-finite target
    vo_curve: np.ndarray = field(default=None, repr=False)


def optimal_plane(theta, psi):
    """Optimal safe plane angle phi. Thesis Eqs (2.24)/(2.25).

    Divergence D3: the thesis says both roots must be tested against Condition
    (2.7) and the section is hyperbolic iff both fail. The flown code takes one
    root and maps it into [0, pi) instead.
    """
    phi = np.arctan((np.cos(theta) * np.sin(psi)) / np.sin(theta))
    if phi < 0:
        phi = np.pi + phi
    return phi


def plane_normal(phi):
    """Normal to the collision-avoidance plane, Section 2.1.2.

    Section 2.1.2 prints `n_o = [0, sin phi, cos phi]`; the sign here is
    negated, matching Eq (2.12)'s rotation `C_p_phi` whose third row is
    `[0, -sin phi, cos phi]`. The thesis text and its own Eq (2.12) disagree,
    and the code follows Eq (2.12) -- which is the consistent choice, since
    `Rx(phi)` is used everywhere else to enter plane coordinates.
    """
    return np.array([0.0, -np.sin(phi), np.cos(phi)])


def classify_conic(phi, v_int, D_vo, d_vo, alpha_vo):
    """Which conic does the avoidance plane cut out of the velocity obstacle?

    `delta` is Eq (2.6), the angle between the VO axis and the plane normal.

    Divergence D4: the hyperbola test is a *band* around pi/2, not the negation
    of Eq (2.7)'s half-space.
    Divergence D5: the PLANE case (apex on the avoidance plane -> point/line/
    V-shape) is handled here, where the thesis drops it from consideration.
    """
    # The VO apex sits at v_int, so `v_int . plane_normal(phi)` -- written out
    # here, and the same quantity as `num` in `conic_curve` -- is its signed
    # distance from the plane. Near zero the section degenerates.
    if abs(v_int[2] * np.cos(phi) - v_int[1] * np.sin(phi)) < 1e-2:
        return PLANE

    n = plane_normal(phi)
    delta = np.abs(np.arccos(np.dot(D_vo / d_vo, n)))
    if abs(np.pi / 2 - delta) <= alpha_vo:
        return HYPERBOLA

    return ELLIPSE


def conic_curve(c, phi, v_int, n_vertices, hyperbolic):
    """Sample the conic section in avoidance-plane coordinates. Eqs (2.13)/(2.14).

    The thesis makes two corrections to Jenie [27] here. They land differently,
    and the difference matters if anyone ever "tidies" this function:

    * **Eq (2.14), `cos phi sin theta_oi` for Jenie's `cos phi sin psi_oi`:**
      present verbatim. `den` matches Eq (2.14) as printed to 3e-16 and differs
      from the uncorrected form by O(1). Do not "simplify" this expression.
    * **Eq (2.13), the negative sign in front of the fraction:** *not* present
      literally -- this computes `a_c = num / den`, where the thesis writes
      `a = -num / D`. It is not a dropped correction. The sign composes with
      divergence D9 (`elevation_azimuth` negates delta_z, and `D_vo` carries
      `-sin(theta)`), and the composition is what is correct, exactly as D9
      warns. Measured: as written, an elliptical section lands on the forward
      nappe of the double cone -- the half that is actually the obstacle -- in
      2837 of 2965 random elliptical encounters, and negating `a_c` to match
      Eq (2.13) literally would invert every one of those. **Verify the
      composition, never one half of it.**

    The remaining 128 (4.3%) land on the backward nappe as written. They are all
    *closing* encounters, so divergence D7 does not explain them; whether that
    is a real geometric case or a defect is open and untested.

    The two branches differ only in the sign of `tan(alpha_vo)`, which is
    exactly a shift of `beta` by pi: they trace the *same* curve from opposite
    ends of the generatrix, and agree to 6e-11 on a grid aligned to the shift.
    Both were checked against the definition of the conic section -- every
    sample lies on the VO cone and in the avoidance plane to 2e-14 rad -- so
    neither branch is an approximation of the other.
    """
    theta, psi, alpha = c.theta, c.psi, c.alpha_vo
    beta = np.linspace(0, 2 * np.pi, n_vertices)

    sin_b, cos_b = np.sin(beta), np.cos(beta)
    tan_a = np.tan(alpha)
    num = v_int[2] * np.cos(phi) - v_int[1] * np.sin(phi)

    if hyperbolic:
        den = (np.cos(phi) * (np.sin(theta) - tan_a * sin_b * np.cos(theta))
               + np.sin(phi) * (np.cos(theta) * np.sin(psi)
                                + cos_b * np.cos(psi) * tan_a
                                + tan_a * sin_b * np.sin(psi) * np.sin(theta)))
        a_c = num / den
        vx = (v_int[0] + a_c * np.cos(psi) * np.cos(theta)
              - a_c * cos_b * tan_a * np.sin(psi)
              + a_c * np.cos(psi) * tan_a * sin_b * np.sin(theta))
        vy = (np.sin(phi) * (v_int[2] - a_c * np.sin(theta)
                             + a_c * tan_a * sin_b * np.cos(theta))
              + np.cos(phi) * (v_int[1] + a_c * np.cos(theta) * np.sin(psi)
                               + a_c * cos_b * np.cos(psi) * tan_a
                               + a_c * tan_a * sin_b * np.sin(psi) * np.sin(theta)))
    else:
        den = (np.cos(phi) * (np.sin(theta) + tan_a * sin_b * np.cos(theta))
               - np.sin(phi) * (cos_b * np.cos(psi) * tan_a
                                - np.cos(theta) * np.sin(psi)
                                + tan_a * sin_b * np.sin(psi) * np.sin(theta)))
        a_c = num / den
        vx = (v_int[0] + a_c * np.cos(psi) * np.cos(theta)
              + a_c * cos_b * tan_a * np.sin(psi)
              - a_c * np.cos(psi) * tan_a * sin_b * np.sin(theta))
        vy = (np.sin(phi) * (v_int[2] - a_c * np.sin(theta)
                             - a_c * tan_a * sin_b * np.cos(theta))
              + np.cos(phi) * (v_int[1] + a_c * np.cos(theta) * np.sin(psi)
                               - a_c * cos_b * np.cos(psi) * tan_a
                               - a_c * tan_a * sin_b * np.sin(psi) * np.sin(theta)))

    return beta, vx, vy


def turn_circle(speed, n_vertices):
    """The circle of reachable velocity directions at a fixed speed."""
    th = np.linspace(-np.pi, np.pi, n_vertices)
    return speed * np.cos(th), speed * np.sin(th)


def dynamics_heuristic(turn):
    """Eq (2.32): overturn to absorb the ownship's transient. Floor is 45 deg.

    Contribution 3 of Section 2.2. Averaging with pi/2 is what puts a hard
    45-degree floor under every turn I-3DVO commands -- the floor Section 4.3.2
    cites when calling the law over-conservative next to the RL agent's 23 deg.
    """
    return np.sign(turn) * (abs(turn) + np.pi / 2) / 2


def ellipse_turns(vx, vy, xcircle, ycircle, n_vertices):
    """Walk the turn circle outward from straight-ahead until it clears the ellipse.

    The ellipse is recovered from the sampled curve rather than from its
    coefficients: the far pair of samples gives the major axis and its midpoint
    the true centre, and the closest approach to that centre gives the minor
    axis. `centroid` (the mean of the samples) is only used for the tilt, which
    is why the two centres are kept apart.
    """
    centroid = np.array([np.mean(vx), np.mean(vy)])

    apex_i = np.argmax(np.sqrt((vx - centroid[0]) ** 2 + (vy - centroid[1]) ** 2))
    apex = np.array([vx[apex_i], vy[apex_i]])

    # Distances from the apex to every sample: the farthest is the other end of
    # the major axis, so it fixes both the semi-major axis and the centre.
    from_apex = np.sqrt((vx[apex_i] - vx) ** 2 + (vy[apex_i] - vy) ** 2)
    far_i = np.argmax(from_apex)
    a = from_apex[far_i] / 2

    xcenter = (vx[apex_i] + vx[far_i]) / 2
    ycenter = (vy[apex_i] + vy[far_i]) / 2
    b = np.min(np.sqrt((vx - xcenter) ** 2 + (vy - ycenter) ** 2))

    tilt = (apex - centroid) / np.linalg.norm(apex - centroid)
    ksi = np.arctan(tilt[1] / tilt[0])

    def inside(i):
        dx, dy = xcircle[i] - xcenter, ycircle[i] - ycenter
        return ((1 / a ** 2) * (dx * np.cos(ksi) + dy * np.sin(ksi)) ** 2
                + (1 / b ** 2) * (dx * np.sin(ksi) - dy * np.cos(ksi)) ** 2) <= 1.01

    straight = n_vertices // 2 - 1

    pos_upper = straight
    while inside(pos_upper):
        pos_upper += 1
        if xcircle[pos_upper] < 0:
            pos_upper = straight
            break

    pos_lower = straight
    while inside(pos_lower):
        pos_lower -= 1
        if xcircle[pos_lower] < 0:
            pos_lower = straight
            break

    turn_upper = (np.arctan(ycircle[pos_upper] / xcircle[pos_upper]) + np.pi / 2) / 2
    turn_lower = (np.arctan(ycircle[pos_lower] / xcircle[pos_lower]) - np.pi / 2) / 2

    return turn_upper, turn_lower


def hyperbola_bounding_lines(c, phi, v_int, beta, vx, vy):
    """The two lines bounding a hyperbolic section. Eqs (2.15)-(2.21).

    Section 2.1.3: a hyperbolic section is bounded by two lines through the
    projected VO apex and the two points where the plane cuts the base of the
    cone. Solving those lines against the turn circle has a closed form, which
    is why the law never has to sweep `beta` in this branch.
    """
    apex_phi = Rx(phi) @ v_int
    z_a = apex_phi[2]

    A = c.d_vo * (np.cos(phi) * np.sin(c.theta)
                  - np.sin(phi) * np.sin(c.psi) * np.cos(c.theta)) + z_a
    B = c.r_vo * np.sin(phi) * np.cos(c.psi)
    C = c.r_vo * (np.sin(phi) * np.sin(c.theta) * np.sin(c.psi)
                  + np.cos(phi) * np.cos(c.theta))

    t1 = np.arccos(A / np.sqrt(B ** 2 + C ** 2)) + np.arctan2(C, B)
    t2 = -np.arccos(-A / np.sqrt(B ** 2 + C ** 2)) + np.arctan2(C, B)
    if t2 < t1:
        t2 += 2 * np.pi

    i1 = np.argmin(np.abs(beta - t1))
    i2 = np.argmin(np.abs(beta - t2))

    line1 = np.polyfit([apex_phi[0], vx[i1]], [apex_phi[1], vy[i1]], 1)
    line2 = np.polyfit([apex_phi[0], vx[i2]], [apex_phi[1], vy[i2]], 1)

    m_upper = max(line1[0], line2[0])
    m_lower = min(line1[0], line2[0])

    return m_upper, m_lower, apex_phi[0], apex_phi[1]


def _bounding_lines_plane(c, phi, x_own, x_int, v_own, v_int):
    """Bounding lines when the VO apex lies on the avoidance plane (V-shape)."""
    u = (np.asarray(x_int) - np.asarray(x_own))
    u = u / np.linalg.norm(u)
    e1 = np.asarray(v_own) / np.linalg.norm(v_own)

    sign_u = np.sign(Rx(phi) @ u)[1]
    angle_u = np.arccos(np.dot(u, e1)) * sign_u

    m_upper = np.tan(angle_u - c.alpha_vo)
    m_lower = np.tan(angle_u + c.alpha_vo)

    v_int_body = Rx(phi) @ v_int
    return m_upper, m_lower, v_int_body[0], v_int_body[1]


def discriminant(m, px, py, speed):
    """Eq (2.30). Negative means the turn circle never reaches the bounding line."""
    return -m ** 2 * px ** 2 + m ** 2 * speed ** 2 + 2 * m * px * py - py ** 2 + speed ** 2


def line_circle_intersection(m, px, py, speed):
    """Where a bounding line meets the turn circle. Eqs (2.26)-(2.29).

    Returns the intersection furthest forward (largest x), which is the one that
    turns the ownship least. Both Chapter 2 and the flight code solve exactly
    this; they differ only in what they do with the answer, so the algebra lives
    here once and the sign and heuristic conventions stay with each caller.

    A negative discriminant makes `root` NaN rather than raising -- see
    divergence D14 at `escape_velocity`, which is where that is caught.
    """
    root = np.sqrt(discriminant(m, px, py, speed))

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


def _line_circle_turn(m, px, py, speed, upper, use_arctan2):
    """The flown turn angle for one bounding line. Eqs (2.26)-(2.29), (2.31).

    `use_arctan2` reproduces a real inconsistency in the flown code: the first
    pass uses arctan2, the speed-up retries use plain arctan (divergence D8b).
    """
    sol_x, sol_y = line_circle_intersection(m, px, py, speed)

    if use_arctan2:
        turn = np.arctan2(sol_y, sol_x)
    else:
        turn = np.arctan(sol_y / sol_x)

    turn = abs(turn) if upper else -abs(turn)
    return dynamics_heuristic(turn)


def _turns_from_bounding_lines(m_upper, m_lower, px, py, speed, params):
    """Turn angles for hyperbolic/V-shaped sections, growing the speed if needed.

    Section 2.2.2: if the discriminant is negative a pure turn cannot escape, so
    scale the speed by integer gain k until it can.
    """
    if discriminant(m_upper, px, py, speed) >= 0:
        turn_upper = _line_circle_turn(m_upper, px, py, speed, True, True)
    else:
        turn_upper = np.pi

    if discriminant(m_lower, px, py, speed) >= 0:
        turn_lower = _line_circle_turn(m_lower, px, py, speed, False, True)
    else:
        turn_lower = -np.pi

    k = 1
    while (discriminant(m_upper, px, py, k * speed) < 0
           or abs(turn_upper) > np.pi / 2 or abs(turn_lower) > np.pi / 2):
        k += 1
        if k > params.max_gain:
            # Divergence D10: the flown loop had no cap and could spin forever.
            break
        turn_upper = _line_circle_turn(m_upper, px, py, k * speed, True, False)
        turn_lower = _line_circle_turn(m_lower, px, py, k * speed, False, False)

    return turn_upper, turn_lower, k


def escape_velocity(x_own, v_own, x_int, v_int, params=None, v_current_target=None):
    """Compute the I-3DVO escape velocity for one ownship/intruder encounter.

    All vectors are in the NED *inertial* frame. Divergence D1: the thesis
    describes the VO in the ownship body frame, but the flown code computed the
    whole law inertially (it rotated the states into the body frame and then
    never used the result). The flight results validate the inertial form.

    Returns a `Solution`. If the collision is not imminent, `engaged` is False
    and `v_target` is `v_current_target` unchanged.
    """
    params = params or Params()
    x_own = np.asarray(x_own, dtype=float)
    v_own = np.asarray(v_own, dtype=float)
    x_int = np.asarray(x_int, dtype=float)
    v_int = np.asarray(v_int, dtype=float)

    if v_current_target is None:
        v_current_target = v_own

    c = cone(x_own, x_int, params)
    v_int_buffered, D_vo, d_vo = buffer_velocity(c, v_int, params)

    engaged = is_collision_imminent(x_own, x_int, v_own, v_int_buffered,
                                    c.alpha_vo, c.d_oi, params.d_sens)
    if not engaged:
        return Solution(v_target=np.asarray(v_current_target, dtype=float),
                        engaged=False)

    phi = optimal_plane(c.theta, c.psi)
    n = plane_normal(phi)
    speed = np.linalg.norm(v_own)
    xcircle, ycircle = turn_circle(speed, params.n_vertices)

    conic = classify_conic(phi, v_int_buffered, D_vo, d_vo, c.alpha_vo)

    if conic == PLANE:
        m_upper, m_lower, px, py = _bounding_lines_plane(
            c, phi, x_own, x_int, v_own, v_int_buffered)
        turn_upper, turn_lower, k = _turns_from_bounding_lines(
            m_upper, m_lower, px, py, speed, params)
        vo_curve = None

    elif conic == HYPERBOLA:
        beta, vx, vy = conic_curve(c, phi, v_int_buffered, params.n_vertices, True)
        m_upper, m_lower, px, py = hyperbola_bounding_lines(
            c, phi, v_int_buffered, beta, vx, vy)
        turn_upper, turn_lower, k = _turns_from_bounding_lines(
            m_upper, m_lower, px, py, speed, params)
        vo_curve = np.hstack((xcircle, ycircle, vx, vy))

    else:
        _, vx, vy = conic_curve(c, phi, v_int_buffered, params.n_vertices, False)
        turn_upper, turn_lower = ellipse_turns(vx, vy, xcircle, ycircle,
                                               params.n_vertices)
        k = 1
        vo_curve = np.hstack((xcircle, ycircle, vx, vy))

    # Divergence D2: the flown code computed a smallest-turn selector here and
    # then unconditionally discarded it, always taking the lower (upward) turn so
    # the quadrotor climbs rather than descends. Section 3.3.1 documents this
    # choice; Section 3.3.4 blames it for the 23c failure. The selector is dead
    # code and is not reproduced -- only its outcome is.
    turn_angle = turn_lower

    e = n.reshape(3, 1)
    R = (e @ e.T + np.cos(turn_angle) * (np.identity(3) - e @ e.T)
         + np.sin(turn_angle) * cpm(n))
    v_target = R @ (k * v_own)

    # Divergence D14 (fixed here, not reproduced): the speed-up loop can leave a
    # turn angle NaN. If the discriminant is negative for only ONE bounding
    # line, that line's `sqrt` yields NaN, and the loop's guard cannot catch it
    # because every comparison against NaN is False -- so the original returned
    # an all-NaN velocity with engaged=True, and the flight layer would have
    # commanded it. Reachable in the hyperbolic (short-sensing) branch.
    #
    # Degrading to "no escape found, hold the current target" is the safe
    # reading: the law could not solve this geometry, so it must not pretend it
    # did. Flagged on the Solution so callers can log it rather than lose it.
    if not np.all(np.isfinite(v_target)):
        return Solution(v_target=np.asarray(v_current_target, dtype=float),
                        engaged=False, conic=conic, phi=phi,
                        turn_upper=turn_upper, turn_lower=turn_lower,
                        gain=k, degenerate=True, vo_curve=vo_curve)

    return Solution(v_target=v_target, engaged=True, conic=conic, phi=phi,
                    turn_upper=turn_upper, turn_lower=turn_lower,
                    turn_angle=turn_angle, gain=k, vo_curve=vo_curve)
