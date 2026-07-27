"""Tests for the RL problem definition.

`rl.env` needs PyBullet and gym, so it is not covered; everything that decides
what the agent sees, is rewarded for, and dies from lives in `rl.scenario` and
is tested here directly. In the original these rules could only be exercised by
launching a training run.
"""

import numpy as np
import pytest

from rl import scenario as sc


def cfg():
    return sc.ScenarioConfig()


def test_observation_is_ten_dimensional_and_matches_eq_4_2():
    own_pos, int_pos = np.array([1.0, 2.0, 6.0]), np.array([4.0, 6.0, 6.0])
    own_vel, int_vel = np.array([0.5, 0.0, 0.0]), np.array([-0.5, 0.0, 0.0])
    c = cfg()

    obs = sc.observation(own_pos, own_vel, int_pos, int_vel, c.goal,
                         c.protected_radius)

    assert obs.shape == (10,)
    np.testing.assert_allclose(obs[0:3], own_pos - int_pos)
    np.testing.assert_allclose(obs[3:6], own_vel - int_vel)
    assert obs[6] == pytest.approx(5.0 - c.protected_radius)   # 3-4-5 triangle
    np.testing.assert_allclose(obs[7:10], own_pos - c.goal)


def test_observation_stays_inside_the_declared_box():
    """Guards against silent clipping at the edges of the spawn box."""
    c = sc.ScenarioConfig.second_agent()
    corners = [(x, y, z) for x in c.intruder_x for y in c.intruder_y
               for z in c.intruder_z]

    for corner in corners:
        obs = sc.observation(c.ownship_start, [0.5, 0, 0], corner,
                             sc.intruder_velocity(c, corner), c.goal,
                             c.protected_radius)
        assert np.all(obs >= sc.OBS_LOW), f"under-runs bounds at {corner}"
        assert np.all(obs <= sc.OBS_HIGH), f"over-runs bounds at {corner}"


def test_turn_matrix_directions():
    """Table 4.2: 0 straight, 1 left (+3 deg), 2 right (-3 deg)."""
    np.testing.assert_allclose(sc.turn_matrix(sc.STRAIGHT), np.eye(3), atol=1e-15)

    forward = np.array([1.0, 0.0, 0.0])
    assert (sc.turn_matrix(sc.LEFT) @ forward)[1] > 0
    assert (sc.turn_matrix(sc.RIGHT) @ forward)[1] < 0


def test_turn_matrix_step_is_three_degrees():
    forward = np.array([1.0, 0.0, 0.0])
    turned = sc.turn_matrix(sc.LEFT) @ forward
    assert np.degrees(np.arctan2(turned[1], turned[0])) == pytest.approx(3.0)


def test_turn_matrix_preserves_speed_and_altitude_component():
    v = np.array([0.4, 0.2, 0.05])
    turned = sc.turn_matrix(sc.RIGHT) @ v
    assert np.linalg.norm(turned) == pytest.approx(np.linalg.norm(v))
    assert turned[2] == pytest.approx(v[2])


def test_turn_matrix_rejects_unknown_action():
    with pytest.raises(ValueError):
        sc.turn_matrix(7)


def test_reward_is_positive_toward_goal_and_negative_away():
    c = cfg()
    assert sc.reward([-9.0, 0, 6], [-10.0, 0, 6], c) > 0
    assert sc.reward([-11.0, 0, 6], [-10.0, 0, 6], c) < 0


def test_reward_progress_equals_distance_closed():
    c = cfg()
    assert sc.reward([-9.0, 0, 6], [-10.0, 0, 6], c) == pytest.approx(1.0)


def test_reward_grants_goal_bonus_of_ten():
    c = cfg()
    at_goal = c.goal.copy()
    value = sc.reward(at_goal, at_goal + np.array([1.0, 0, 0]), c)
    assert value == pytest.approx(1.0 + 10.0)


def test_reward_cannot_see_the_intruder_at_all():
    """Section 4.2.4 deliberately omits b_col, following [36], which found it
    raises training variance. Collisions are discouraged only because they end
    the episode and cut off future reward.

    Asserted structurally -- the reward signature takes no intruder state -- so
    that adding a penalty is a deliberate change, not a drive-by 'fix'.
    """
    import inspect
    params = list(inspect.signature(sc.reward).parameters)
    assert params == ["own_pos", "previous_own_pos", "config"]
    assert not any("int" in p for p in params)


def test_termination_detects_collision():
    c = cfg()
    assert sc.termination([0, 0, 6], [0.5, 0, 6], 1.0, c) == sc.COLLISION


def test_termination_detects_ground_and_goal_and_timeout():
    c = cfg()
    assert sc.termination([0, 0, 0.05], [30, 0, 6], 1.0, c) == sc.GROUND
    assert sc.termination(c.goal, [30, 0, 6], 1.0, c) == sc.GOAL
    assert sc.termination([0, 0, 6], [30, 0, 6], 99.0, c) == sc.TIMEOUT


def test_termination_detects_undocumented_domain_exit():
    """Divergence D11: a fifth criterion not in Section 4.2.5's list of four."""
    c = cfg()
    assert sc.termination([60.0, 0, 6], [0, 30, 6], 1.0, c) == sc.OUTSIDE


def test_termination_returns_none_mid_episode():
    assert sc.termination([-5, 0, 6], [5, 0, 6], 10.0, cfg()) is None


def test_collision_outranks_timeout():
    """Ordering matters for the metrics: a late collision must not be a timeout."""
    c = cfg()
    assert sc.termination([0, 0, 6], [0.2, 0, 6], 999.0, c) == sc.COLLISION


def test_may_act_gates_on_degrees_not_metres():
    """Divergence D13: the thesis states Eq (4.4) as a 0.01 m/s velocity gate;
    the code that trained the agents gated on heading error in DEGREES."""
    c = cfg()
    assert sc.may_act([1.0, 0, 0], [1.0, 0, 0], c)
    assert not sc.may_act([1.0, 0, 0], sc.turn_matrix(sc.LEFT) @ [1.0, 0, 0], c)

    # A velocity differing by far more than 0.01 m/s but aligned in direction
    # still passes the gate -- which a metres-based reading would forbid.
    assert sc.may_act([1.0, 0, 0], [5.0, 0, 0], c)


def test_heading_error_is_zero_for_parallel_and_180_for_opposed():
    assert sc.heading_error_deg([1, 0, 0], [2, 0, 0]) == pytest.approx(0.0)
    assert sc.heading_error_deg([1, 0, 0], [-1, 0, 0]) == pytest.approx(180.0)


def test_heading_error_is_safe_for_zero_velocity():
    assert sc.heading_error_deg([0, 0, 0], [1, 0, 0]) == 0.0


def test_intruder_velocity_reaches_the_conflict_on_schedule():
    c = cfg()
    start = np.array([12.0, 3.0, 6.0])
    v = sc.intruder_velocity(c, start)
    np.testing.assert_allclose(start + v * c.time_to_collision,
                               c.collision_point, atol=1e-12)


def test_first_agent_confines_the_intruder_to_the_goal_plane():
    c = sc.ScenarioConfig()
    rng = np.random.default_rng(0)
    zs = [sc.sample_intruder_start(c, rng)[2] for _ in range(50)]
    assert all(z == pytest.approx(6.0) for z in zs)


def test_second_agent_spreads_the_intruder_in_altitude():
    """Section 4.4: the z constraint is lifted."""
    c = sc.ScenarioConfig.second_agent()
    rng = np.random.default_rng(0)
    zs = [sc.sample_intruder_start(c, rng)[2] for _ in range(50)]
    assert min(zs) >= 1.0 and max(zs) <= 15.0
    assert max(zs) - min(zs) > 5.0


def test_sampled_intruder_stays_in_the_configured_box():
    c = sc.ScenarioConfig.second_agent()
    rng = np.random.default_rng(1)
    for _ in range(200):
        x, y, z = sc.sample_intruder_start(c, rng)
        assert c.intruder_x[0] <= x <= c.intruder_x[1]
        assert c.intruder_y[0] <= y <= c.intruder_y[1]
        assert c.intruder_z[0] <= z <= c.intruder_z[1]
