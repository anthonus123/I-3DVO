"""Unit tests for the I-3DVO law, independent of the flight logs.

These pin the properties the thesis states, so a future refactor cannot quietly
change the algorithm even where no recorded data covers it.
"""

import numpy as np
import pytest

from i3dvo import (ELLIPSE, Params, buffer_velocity, classify_conic, cone,
                   escape_velocity, is_collision_imminent, optimal_plane,
                   plane_normal)
from i3dvo.geometry import cpm, elevation_azimuth
from i3dvo.avoidance import dynamics_heuristic

# A converging encounter with a genuine vertical offset. The offset matters:
# see test_level_encounter_is_singular below.
HEAD_ON = dict(x_own=np.array([0.0, 0.0, -5.0]),
               v_own=np.array([1.0, 0.0, 0.0]),
               x_int=np.array([16.0, 4.0, -8.0]),
               v_int=np.array([-1.0, -0.5, 0.375]))


def test_cone_opening_angle_grows_as_intruder_nears():
    """alpha_vo is the half-angle subtended by the protected zone (Eq 2.3)."""
    p = Params(rpz=1.0)
    far = cone([0, 0, 0], [20, 0, 0], p)
    near = cone([0, 0, 0], [4, 0, 0], p)
    assert near.alpha_vo > far.alpha_vo


def test_cone_matches_closed_form():
    """Eqs (2.1)-(2.3) for a purely along-x encounter."""
    p = Params(rpz=1.0)
    c = cone([0, 0, 0], [10, 0, 0], p)
    assert c.d_oi == pytest.approx(10.0)
    assert c.d_vo == pytest.approx((100 - 1) / 10)
    assert c.r_vo == pytest.approx(np.sqrt(99) / 10)
    assert c.alpha_vo == pytest.approx(np.arctan(c.r_vo / c.d_vo))


def test_plane_normal_is_unit_and_perpendicular_to_body_x():
    for phi in np.linspace(-np.pi, np.pi, 9):
        n = plane_normal(phi)
        assert np.linalg.norm(n) == pytest.approx(1.0)
        assert n[0] == 0.0


def test_optimal_plane_is_mapped_into_upper_half():
    """Divergence D3: one root, folded into [0, pi)."""
    for theta in (-0.6, -0.2, 0.2, 0.6):
        for psi in (-0.5, -0.1, 0.1, 0.5):
            assert 0.0 <= optimal_plane(theta, psi) < np.pi


def test_cpm_is_skew_symmetric_and_reproduces_cross_product():
    a = np.array([0.3, -1.2, 2.0])
    b = np.array([-1.0, 0.5, 0.7])
    np.testing.assert_allclose(cpm(a), -cpm(a).T, atol=1e-15)
    np.testing.assert_allclose(cpm(a) @ b, np.cross(a, b), atol=1e-15)


def test_elevation_azimuth_loses_quadrant_behind_ownship():
    """Divergence D8, asserted so nobody 'fixes' it without a decision.

    An intruder directly behind reports the same azimuth as one directly ahead,
    because the flown code used arctan rather than arctan2.
    """
    ahead = elevation_azimuth([0, 0, 0], [10.0, 2.0, 0.0])
    behind = elevation_azimuth([0, 0, 0], [-10.0, -2.0, 0.0])
    assert ahead[1] == pytest.approx(behind[1])


def test_imminence_requires_intruder_within_sensing_range():
    """Eq (2.5): the second clause gates on d_sens."""
    c = cone(HEAD_ON["x_own"], HEAD_ON["x_int"], Params())
    args = (HEAD_ON["x_own"], HEAD_ON["x_int"], HEAD_ON["v_own"],
            HEAD_ON["v_int"], c.alpha_vo, c.d_oi)
    assert is_collision_imminent(*args, d_sens=50.0)
    assert not is_collision_imminent(*args, d_sens=1.0)


def test_heuristic_never_turns_less_than_45_degrees():
    """Eq (2.32) averages with pi/2, so |turn| >= pi/4 always.

    This is the over-conservatism Section 4.3.2 flags: the RL agent resolved
    comparable conflicts with 23 degrees.
    """
    for turn in np.linspace(-np.pi / 2, np.pi / 2, 21):
        if turn == 0:
            continue
        assert abs(dynamics_heuristic(turn)) >= np.pi / 4 - 1e-12


def test_heuristic_preserves_turn_direction():
    assert dynamics_heuristic(0.3) > 0
    assert dynamics_heuristic(-0.3) < 0


def test_no_engagement_leaves_target_untouched():
    """Outside the sensing distance the law is a pass-through."""
    p = Params(d_sens=1.0)
    current = np.array([1.0, 2.0, 3.0])
    sol = escape_velocity(HEAD_ON["x_own"], HEAD_ON["v_own"], HEAD_ON["x_int"],
                          HEAD_ON["v_int"], p, v_current_target=current)
    assert not sol.engaged
    np.testing.assert_array_equal(sol.v_target, current)


def test_engagement_produces_upward_escape():
    """Section 3.3.1: the applied turn is always the lower (climbing) solution.

    NED, so 'up' is a negative z component -- the escape must not dive.
    """
    p = Params(d_sens=50.0)
    sol = escape_velocity(HEAD_ON["x_own"], HEAD_ON["v_own"], HEAD_ON["x_int"],
                          HEAD_ON["v_int"], p)
    assert sol.engaged
    assert sol.turn_angle == sol.turn_lower
    assert sol.v_target[2] < 0


def test_escape_preserves_speed_when_gain_is_one():
    """A pure turn is a rotation, so it cannot change |v| unless k > 1."""
    p = Params(d_sens=50.0)
    sol = escape_velocity(HEAD_ON["x_own"], HEAD_ON["v_own"], HEAD_ON["x_int"],
                          HEAD_ON["v_int"], p)
    assert sol.gain == 1
    assert np.linalg.norm(sol.v_target) == pytest.approx(
        np.linalg.norm(HEAD_ON["v_own"]))


def test_escape_velocity_leaves_the_velocity_obstacle():
    """The whole point: after the maneuver the collision is no longer imminent.

    Checked against the **buffered** intruder velocity, which is what the law
    actually solves against. Testing against the raw velocity would be weaker:
    buffering inflates the obstacle, so clearing the inflated cone implies
    clearing the raw one but not the reverse -- the test would pass even where
    the algorithm failed to clear the cone it was solving.
    """
    p = Params(d_sens=50.0)
    sol = escape_velocity(HEAD_ON["x_own"], HEAD_ON["v_own"], HEAD_ON["x_int"],
                          HEAD_ON["v_int"], p)
    assert sol.engaged

    c = cone(HEAD_ON["x_own"], HEAD_ON["x_int"], p)
    v_buffered, _, _ = buffer_velocity(c, HEAD_ON["v_int"], p)

    assert not is_collision_imminent(HEAD_ON["x_own"], HEAD_ON["x_int"],
                                     sol.v_target, v_buffered,
                                     c.alpha_vo, c.d_oi, p.d_sens)


def test_far_encounter_cuts_an_ellipse():
    """Section 2.1.2: at long range the safe plane gives an elliptical section."""
    p = Params(d_sens=50.0)
    c = cone(HEAD_ON["x_own"], HEAD_ON["x_int"], p)
    phi = optimal_plane(c.theta, c.psi)
    assert classify_conic(phi, HEAD_ON["v_int"], c.D_vo, c.d_vo,
                          c.alpha_vo) == ELLIPSE


def test_gain_loop_is_capped():
    """Divergence D10: the flown speed-up loop could not terminate."""
    p = Params(d_sens=50.0, max_gain=3)
    sol = escape_velocity(HEAD_ON["x_own"], HEAD_ON["v_own"], HEAD_ON["x_int"],
                          HEAD_ON["v_int"], p)
    assert sol.gain <= p.max_gain + 1


def test_level_encounter_is_singular():
    """Eq (2.24) divides by sin(theta), so a perfectly level encounter is
    degenerate -- and level is the common urban case.

    numpy returns +-pi/2 rather than raising, so the failure is silent: the
    "optimal" plane collapses to a fixed vertical plane no matter the azimuth.
    Asserted here so the behaviour is visible rather than discovered in flight.
    """
    with np.errstate(divide="ignore", invalid="ignore"):
        level = [optimal_plane(0.0, psi) for psi in (-0.5, -0.1, 0.1, 0.5)]
    assert all(abs(p) == pytest.approx(np.pi / 2) for p in level)
    assert len(set(np.round(level, 12))) == 1  # azimuth has no influence


def test_buffer_rate_changes_the_answer():
    """Guards the w=1 vs w=2 discrepancy: the buffer is not cosmetic."""
    kw = dict(d_sens=50.0)
    a = escape_velocity(HEAD_ON["x_own"], HEAD_ON["v_own"], HEAD_ON["x_int"],
                        HEAD_ON["v_int"], Params(buffer_rate=1.0, **kw))
    b = escape_velocity(HEAD_ON["x_own"], HEAD_ON["v_own"], HEAD_ON["x_int"],
                        HEAD_ON["v_int"], Params(buffer_rate=2.0, **kw))
    assert a.turn_lower != b.turn_lower
