"""Coverage for the HYPERBOLA and PLANE branches.

These are the thesis's actual contribution — Section 2.2 exists because at short
sensing distances no avoidance plane yields an ellipse — and they have **zero**
coverage from the flight logs: all 18 reproducible runs cut an ellipse.

Choosing the branch is pure geometry (`classify_conic`), so it can be exercised
without any quadrotor dynamics. Doing that is what surfaced D14.
"""

import numpy as np
import pytest

from i3dvo import (ELLIPSE, HYPERBOLA, PLANE, Params, classify_conic, cone,
                   escape_velocity, optimal_plane)
from i3dvo.velocity_obstacle import buffer_velocity


def branch_of(x_own, v_own, x_int, v_int, params):
    """Which conic the law would cut for this encounter."""
    c = cone(x_own, x_int, params)
    v_buf, D_vo, d_vo = buffer_velocity(c, v_int, params)
    return classify_conic(optimal_plane(c.theta, c.psi), v_buf, D_vo, d_vo,
                          c.alpha_vo)


def sweep(n=4000, seed=0, max_range=4.0):
    """Random short-range encounters — the regime Section 2.2 addresses."""
    rng = np.random.default_rng(seed)
    x_own = np.array([0.0, 0.0, -5.0])
    v_own = np.array([1.0, 0.0, 0.0])

    for _ in range(n):
        offset = rng.uniform(-max_range, max_range, 3)
        offset[0] = abs(offset[0]) + 1.0          # keep the intruder ahead
        yield x_own, v_own, x_own + offset, rng.uniform(-2.0, 2.0, 3)


@pytest.fixture(scope="module")
def encounters_by_branch():
    """Bucket a short-range sweep by the conic branch it takes."""
    np.seterr(all="ignore")
    params = Params(d_sens=50.0)
    buckets = {ELLIPSE: [], HYPERBOLA: [], PLANE: []}

    for x_own, v_own, x_int, v_int in sweep():
        buckets[branch_of(x_own, v_own, x_int, v_int, params)].append(
            (x_own, v_own, x_int, v_int))
    return buckets


def test_short_sensing_reaches_every_branch(encounters_by_branch):
    """If this fails the other tests here are silently vacuous."""
    for branch in (ELLIPSE, HYPERBOLA, PLANE):
        assert encounters_by_branch[branch], f"no {branch} encounters generated"


def test_hyperbola_branch_terminates_and_is_finite(encounters_by_branch):
    """Every hyperbolic encounter must produce a usable command or admit defeat.

    This is the assertion that caught D14: the original returned an all-NaN
    velocity with engaged=True, which the flight layer would have commanded.
    """
    np.seterr(all="ignore")
    params = Params(d_sens=50.0)

    for x_own, v_own, x_int, v_int in encounters_by_branch[HYPERBOLA]:
        sol = escape_velocity(x_own, v_own, x_int, v_int, params)
        assert np.all(np.isfinite(sol.v_target)), (
            f"non-finite command for intruder at {x_int}")
        if sol.engaged:
            assert not sol.degenerate
            assert np.isfinite(sol.turn_angle)


def test_plane_branch_terminates_and_is_finite(encounters_by_branch):
    np.seterr(all="ignore")
    params = Params(d_sens=50.0)

    for x_own, v_own, x_int, v_int in encounters_by_branch[PLANE]:
        sol = escape_velocity(x_own, v_own, x_int, v_int, params)
        assert np.all(np.isfinite(sol.v_target))


def test_degenerate_solutions_hold_the_previous_target():
    """D14's safe degradation: no escape found means keep the current heading,
    not command NaN and not silently claim success."""
    np.seterr(all="ignore")
    params = Params(d_sens=50.0)
    hold = np.array([1.0, 0.0, 0.0])

    degenerate = 0
    for x_own, v_own, x_int, v_int in sweep(seed=0):
        sol = escape_velocity(x_own, v_own, x_int, v_int, params,
                              v_current_target=hold)
        if sol.degenerate:
            degenerate += 1
            assert not sol.engaged
            np.testing.assert_array_equal(sol.v_target, hold)

    assert degenerate > 0, "sweep no longer exercises the degenerate path"


def test_speed_up_gain_engages_at_short_range(encounters_by_branch):
    """Section 2.2.2: when a pure turn cannot escape, the speed is scaled by k.

    No flight log exercises this -- k == 1 in every reproducible run.
    """
    np.seterr(all="ignore")
    params = Params(d_sens=50.0)

    gains = [escape_velocity(*e, params).gain
             for e in encounters_by_branch[HYPERBOLA]]
    assert max(gains) > 1, "speed-up path never triggered"


def test_gain_scales_the_commanded_speed():
    """When k > 1 the command must actually be faster, not just flagged."""
    np.seterr(all="ignore")
    params = Params(d_sens=50.0)

    for x_own, v_own, x_int, v_int in sweep(seed=3):
        sol = escape_velocity(x_own, v_own, x_int, v_int, params)
        if sol.engaged and sol.gain > 1:
            assert np.linalg.norm(sol.v_target) == pytest.approx(
                sol.gain * np.linalg.norm(v_own))
            return
    pytest.skip("no speed-up encounter in this sweep")


def test_long_range_is_elliptical_short_range_is_not():
    """The premise of Section 2.2: geometry that is fine at range stops being
    elliptical as the intruder closes."""
    np.seterr(all="ignore")
    params = Params(d_sens=50.0)
    x_own, v_own = np.array([0.0, 0.0, -5.0]), np.array([1.0, 0.0, 0.0])
    direction = np.array([1.0, 0.25, -0.2])
    v_int = np.array([-1.0, -0.2, 0.15])

    branches = {branch_of(x_own, v_own, x_own + direction * r, v_int, params)
                for r in (2.0, 3.0, 4.0, 20.0, 30.0)}
    assert ELLIPSE in branches
    assert branches != {ELLIPSE}, "short range never leaves the elliptical case"
