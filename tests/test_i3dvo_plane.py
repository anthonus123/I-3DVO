"""I-3DVO's own plane rule, carried to several intruders.

`planes.select_i3dvo` exists to answer one question the paper asks about the
thesis: what does contribution 1 -- the closed-form optimal avoidance plane --
cost once there is more than one aircraft? It is measured against the twelve
plane family and against the global sphere search, so it has to be a *fair*
model of the rule rather than a weak one. These tests pin the three properties
that fairness rests on.
"""

import numpy as np

from i3dvo import optimal_plane, plane_normal
from multi import planes, policy
from multi.obstacle import Obstacle, any_contains, build


def _population(rng, count, speed=1.0):
    """Intruders closing on an ownship flying `+x`, the paper's static draw."""
    v_own = np.array([speed, 0.0, 0.0])
    intruders = []
    for _ in range(count):
        direction = rng.normal(size=3)
        direction /= np.linalg.norm(direction)
        intruders.append((rng.uniform(2.0, 10.0) * direction,
                          v_own - rng.uniform(0.8, 2.5) * direction))

    return v_own, build(np.zeros(3), v_own, intruders, 1.0, 10.0, margin=0.5)


def test_the_single_plane_never_returns_a_velocity_inside_an_obstacle():
    """Safety is not traded for the comparison being unflattering.

    The rule searches one great circle but must still admit only directions
    outside *every* obstacle, which is Jenie's multiple-encounter test. If it
    ever returned a velocity inside one, the measured advantage of the sphere
    would be an artefact of a broken baseline rather than a result.
    """
    rng = np.random.default_rng(11)
    checked = 0
    for count in (1, 2, 4, 8):
        for _ in range(60):
            v_own, obstacles = _population(rng, count)
            choice = planes.select_i3dvo(v_own, obstacles)
            if choice.engaged and choice.feasible:
                assert not any_contains(obstacles, choice.velocity)
                checked += 1

    assert checked > 100, "the sweep never produced a feasible escape to check"


def test_it_never_turns_less_than_the_global_search_beyond_the_lattice_spacing():
    """One great circle is a subset of the sphere -- but only exactly so.

    Mathematically the restricted optimum cannot beat the global one. The two
    *implementations* are both discretisations, and they are not equally fine
    in the same place: `policy.select` picks the best of a 4096-point lattice
    and then bisects along the single great circle leading to it, so its answer
    can exceed the true minimum by up to the lattice spacing, whereas this rule
    samples its one circle at a degree and bisects there.

    So the restricted search does occasionally return a slightly smaller turn,
    by a fraction of a degree. That is a fact about the reference and not about
    the rule, and it bounds how finely the plane-versus-sphere comparison in
    the paper can be read: differences at or below `LATTICE_SPACING` are not
    measurable. Asserted with that tolerance rather than silenced.
    """
    spacing = 2.0 / np.sqrt(policy.LATTICE_POINTS)      # ~0.031 rad, ~1.8 deg
    rng = np.random.default_rng(12)
    for count in (1, 2, 4, 8):
        for _ in range(40):
            v_own, obstacles = _population(rng, count)
            single = planes.select_i3dvo(v_own, obstacles)
            best = policy.select(v_own, obstacles)
            if single.engaged and single.feasible and best.feasible:
                assert single.turn >= best.turn - spacing


def test_the_plane_is_the_closed_form_the_thesis_prints():
    """The chosen plane is Eq (2.24)/(2.25) for the intruder being resolved.

    Checked against `i3dvo.optimal_plane` called directly on the line-of-sight
    angles, so this pins the claim that the baseline really is I-3DVO's rule and
    not merely "some single plane".
    """
    heading = np.array([1.0, 0.0, 0.0])
    relative = np.array([6.0, 2.5, -1.5])
    obstacle = Obstacle(relative, np.array([-1.0, -0.4, 0.25]), 1.5)

    phi = planes.i3dvo_plane_angle(heading, obstacle)

    # In this frame the heading is +x, so the frame is the identity and the
    # angles are those of the raw relative position.
    xy = np.hypot(relative[0], relative[1])
    theta = np.arctan(-relative[2] / xy)
    psi = np.arctan(relative[1] / relative[0])

    assert phi == optimal_plane(theta, psi)

    # And the great circle it induces really lies in that plane: the normal is
    # orthogonal to both the heading and the in-plane perpendicular.
    normal = planes.plane_frame(heading) @ plane_normal(phi)
    perpendicular = np.cross(normal, heading)
    assert abs(float(normal @ heading)) < 1e-12
    assert abs(float(normal @ perpendicular)) < 1e-12


def test_it_reports_an_empty_set_rather_than_inventing_a_velocity():
    """A single plane can be wholly blocked where the sphere is not.

    That outcome is the point of the experiment, so it must be reported as
    infeasible with the current velocity returned unchanged -- never as a turn
    the caller would then fly.
    """
    rng = np.random.default_rng(13)
    empty = 0
    for _ in range(400):
        v_own, obstacles = _population(rng, 8)
        choice = planes.select_i3dvo(v_own, obstacles)
        if choice.engaged and not choice.feasible:
            empty += 1
            assert np.array_equal(choice.velocity, v_own)
            assert choice.turn == 0.0

    assert empty > 0, "no empty-set case arose; the experiment would be vacuous"


def test_the_speed_ladder_default_is_inert_here_too():
    """`speed_gains=(1.0,)` must be the identical computation, as in `policy`."""
    rng = np.random.default_rng(14)
    for count in (1, 4, 16):
        for _ in range(30):
            v_own, obstacles = _population(rng, count)
            plain = planes.select_i3dvo(v_own, obstacles)
            spelled = planes.select_i3dvo(v_own, obstacles, speed_gains=(1.0,))

            assert np.array_equal(plain.velocity, spelled.velocity)
            assert plain.turn == spelled.turn
            assert plain.feasible == spelled.feasible
            assert plain.engaged == spelled.engaged
