"""The multi-intruder extension: geometry, selection, and the two claims it makes.

Runs without ROS, Gazebo or a simulator, like the rest of the suite. The two
substantive claims -- that the policy is correct for N = 1 against the validated
`i3dvo` reference, and that continuous re-planning is a requirement rather than
a refinement -- are pinned here, not only measured in `multi/experiments.py`.
"""

import numpy as np
import pytest

from i3dvo import Params, escape_velocity
from multi import build, cone_half_angle, sample_encounter, select
from multi.obstacle import Obstacle, blocked_mask
from multi.simulate import run, run_stream
from multi.stream import launch, sample_stream

OWN_VELOCITY = np.array([1.0, 0.0, 0.0])


# -- cone geometry --------------------------------------------------------

def test_cone_half_angle_matches_the_closed_form():
    assert cone_half_angle(2.0, 1.0) == pytest.approx(np.pi / 6)
    assert cone_half_angle(1.0, 1.0) == pytest.approx(np.pi / 2)


def test_inside_the_protected_zone_forbids_everything():
    """Once the intruder is inside `r_pz` the cone is a half space."""
    assert cone_half_angle(0.5, 1.0) == pytest.approx(np.pi / 2)


def test_a_receding_relative_velocity_is_not_a_collision():
    """D7 is deliberately NOT reproduced here.

    `i3dvo.is_collision_imminent` compares `abs(cos)` against
    `abs(cos(alpha))`, so it fires when the relative velocity points away from
    the intruder as well as toward it. With one intruder that is merely
    conservative; with N it can forbid a large part of the sphere on account of
    obstacles that are receding, and empty a feasible set that is not empty.
    """
    obstacle = Obstacle(np.array([10.0, 0.0, 0.0]), np.zeros(3), rpz=1.0)

    assert obstacle.contains(np.array([1.0, 0.0, 0.0]))       # closing, head on
    assert not obstacle.contains(np.array([-1.0, 0.0, 0.0]))  # receding


def test_blocked_mask_agrees_with_the_scalar_test():
    """The vectorised path is what the policy actually searches with."""
    rng = np.random.default_rng(3)
    obstacles = [Obstacle(rng.normal(size=3) * 4.0, rng.normal(size=3) * 0.5, 1.0)
                 for _ in range(5)]
    velocities = rng.normal(size=(200, 3))

    mask = blocked_mask(obstacles, velocities)
    scalar = [any(o.contains(v) for o in obstacles) for v in velocities]

    assert list(mask) == scalar


# -- the selection --------------------------------------------------------

def test_a_clear_velocity_is_left_alone():
    """The policy is streamed every cycle, so it must be inert when it can be."""
    obstacles = build(np.zeros(3), OWN_VELOCITY,
                      [(np.array([0.0, 20.0, 0.0]), np.zeros(3))], 1.0, 10.0)
    choice = select(OWN_VELOCITY, obstacles)

    assert not choice.engaged
    assert choice.turn == 0.0
    assert np.allclose(choice.velocity, OWN_VELOCITY)


def test_the_chosen_velocity_clears_every_obstacle():
    """The defining property, over random multi-intruder geometry."""
    rng = np.random.default_rng(11)
    for _ in range(300):
        intruders = []
        for _ in range(rng.integers(2, 6)):
            direction = rng.normal(size=3)
            direction /= np.linalg.norm(direction)
            position = rng.uniform(3.0, 9.0) * direction
            intruders.append((position, OWN_VELOCITY - rng.uniform(0.8, 2.0) * direction))

        obstacles = build(np.zeros(3), OWN_VELOCITY, intruders, 1.0, 10.0)
        choice = select(OWN_VELOCITY, obstacles)
        if not choice.engaged or not choice.feasible:
            continue

        assert not blocked_mask(obstacles, choice.velocity[None, :])[0]


def test_speed_is_preserved():
    """`k = 1`, as the thesis's escape is, so the search space is a sphere."""
    obstacles = build(np.zeros(3), OWN_VELOCITY,
                      [(np.array([5.0, 0.0, 0.0]), np.array([-1.0, 0.0, 0.0]))],
                      1.0, 10.0)
    choice = select(OWN_VELOCITY, obstacles)

    assert choice.engaged
    assert np.linalg.norm(choice.velocity) == pytest.approx(1.0, abs=1e-9)


def test_an_empty_feasible_set_is_reported_not_hidden():
    """Surrounded on every side, the honest answer is 'no solution'.

    Six intruders converging from the vertices of an octahedron leave nothing
    on the sphere. The policy must say so rather than return an arbitrary
    velocity -- an empty feasible set is a real outcome of the multi-intruder
    problem and the caller has to be able to see it.
    """
    axes = [np.array(v, dtype=float) for v in
            ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1))]
    # Close in, so each cone is wide, and closing hard from every direction.
    intruders = [(1.2 * a, -6.0 * a) for a in axes]

    obstacles = build(np.zeros(3), OWN_VELOCITY, intruders, 1.0, 10.0)
    choice = select(OWN_VELOCITY, obstacles)

    assert choice.engaged
    assert not choice.feasible


# -- N = 1 against the validated reference --------------------------------

def test_for_one_intruder_the_policy_is_as_safe_as_the_thesis_law():
    """Both must leave the collision cone; the policy must not turn more.

    `i3dvo` is the reference here because it reproduces 47 recorded 2021 runs
    bit-exactly. The thesis turns further on purpose -- Eq (2.32) overturns to
    absorb the ownship's transient, which is why it has a 45 degree floor -- so
    the claim tested is that the minimum-turn policy is *no less safe* and
    *no more aggressive*, not that the two agree.
    """
    np.seterr(all="ignore")
    params = Params(rpz=1.0, d_sens=10.0, buffer_rate=0.0)
    rng = np.random.default_rng(20260731)

    engaged = 0
    for _ in range(600):
        direction = rng.normal(size=3)
        direction /= np.linalg.norm(direction)
        if direction[0] < 0.2:
            continue

        position = rng.uniform(3.0, 9.5) * direction
        velocity = OWN_VELOCITY - rng.uniform(0.8, 2.5) * direction

        solution = escape_velocity(np.zeros(3), OWN_VELOCITY, position, velocity, params)
        if not solution.engaged:
            continue

        engaged += 1
        obstacles = build(np.zeros(3), OWN_VELOCITY, [(position, velocity)],
                          params.rpz, params.d_sens, margin=0.0)
        choice = select(OWN_VELOCITY, obstacles)

        assert choice.feasible
        assert not blocked_mask(obstacles, choice.velocity[None, :])[0]
        assert choice.turn <= abs(solution.turn_angle) + 1e-9

    assert engaged > 100, "the sample stopped exercising the comparison"


# -- the two scenario claims ----------------------------------------------

def test_a_fixed_collision_point_does_not_pose_a_multi_intruder_problem():
    """Why `multi/stream.py` exists, pinned so the mistake is not repeated.

    Aim N intruders at the one point the ownship would occupy and a single
    small turn evades all of them at once, however large N is. The scenario
    looks like a multi-intruder test and is not one.
    """
    rng = np.random.default_rng(7)
    turns = []
    for _ in range(40):
        outcome = run(sample_encounter(rng, count=16, spread=0.0), d_sens=10.0)
        assert not outcome.collided
        turns.append(np.degrees(outcome.max_turn))

    # Sixteen simultaneous intruders, and the manoeuvre is still small.
    assert np.median(turns) < 30.0


def test_continuous_replanning_is_required_once_there_is_more_than_one():
    """The headline claim of the paper, at a sample size a test can afford.

    With one intruder, committing to a single escape velocity is enough -- which
    is what `ode4.m`'s 1e-5 gate does, and why the thesis never had to notice.
    With two it fails most of the time.
    """
    def collisions(count, replan, runs=60):
        rng = np.random.default_rng(11)
        return sum(run_stream(sample_stream(rng, count=count), d_sens=10.0,
                              replan=replan).collided for _ in range(runs))

    assert collisions(1, replan=False) == 0
    assert collisions(1, replan=True) == 0

    assert collisions(2, replan=False) > 30          # commit-once fails often
    assert collisions(2, replan=True) == 0           # re-planning does not


def test_a_launched_intruder_is_actually_on_a_collision_course():
    """The stream is only a test of the method if its intruders really collide."""
    rng = np.random.default_rng(5)
    stream = sample_stream(rng, count=8)

    checked = 0
    for index in range(stream.count):
        launched = launch(stream, index, np.zeros(3), OWN_VELOCITY)
        if launched is None:
            continue
        position, velocity = launched
        # Closest approach under constant velocities must be ~0.
        relative_v = OWN_VELOCITY - velocity
        t = -float(position @ -relative_v) / float(relative_v @ relative_v)
        miss = np.linalg.norm(-position + relative_v * t)
        assert miss < 1e-6
        checked += 1

    assert checked >= 4


# ---------------------------------------------------------------------------
# Recording a run. The figures are drawn from these traces, so a trace that
# disagreed with the run it came from would put a wrong picture in the paper.
# ---------------------------------------------------------------------------

def test_recording_a_trace_does_not_change_the_run():
    """`trace=True` must be an observation, not a different simulation."""
    for replan in (True, False):
        plain = run_stream(sample_stream(np.random.default_rng(331), count=4),
                           replan=replan)
        traced = run_stream(sample_stream(np.random.default_rng(331), count=4),
                            replan=replan, trace=True)

        assert plain.trace is None
        assert traced.trace is not None
        assert plain.collided == traced.collided
        assert plain.engagements == traced.engagements
        assert plain.max_binding == traced.max_binding
        assert plain.min_separation == pytest.approx(traced.min_separation)


def test_the_trace_reproduces_the_outcome_it_reports():
    """Every summary number must be recoverable from the recorded history."""
    outcome = run_stream(sample_stream(np.random.default_rng(331), count=4),
                         replan=True, trace=True)
    trace = outcome.trace
    separations = trace.separations()

    assert np.nanmin(separations) == pytest.approx(outcome.min_separation)
    assert sum(1 for turn in trace.turn if turn > 0.0) == outcome.engagements
    assert max(trace.live) == outcome.max_live
    assert max(trace.binding) == outcome.max_binding
    assert len(trace.times) == len(trace.own_position) == len(trace.positions)


def test_a_breach_is_recorded_where_it_happens():
    """The commit-once run collides, and the trace stops at the collision."""
    outcome = run_stream(sample_stream(np.random.default_rng(331), count=4),
                         replan=False, trace=True)

    assert outcome.collided
    assert outcome.trace.collided_at == pytest.approx(outcome.trace.times[-1])
    assert np.nanmin(outcome.trace.separations()[-1]) <= 1.0


def test_the_exemplar_encounter_still_makes_the_papers_point():
    """Seed 331 is quoted in the paper; pin what is quoted about it.

    Commit-once breaches, re-planning clears, and the second decision has two
    obstacles binding at once -- which is what makes it multi-intruder rather
    than two pairwise conflicts in a row.
    """
    committed = run_stream(sample_stream(np.random.default_rng(331), count=4),
                           replan=False, trace=True)
    replanned = run_stream(sample_stream(np.random.default_rng(331), count=4),
                           replan=True, trace=True)

    assert committed.collided and committed.min_separation < 1.0
    assert not replanned.collided and replanned.min_separation >= 1.5
    assert replanned.engagements == 2
    assert replanned.max_binding == 2

    # The runs are one run until the second decision, which is the whole point:
    # the difference is not the geometry, it is whether the law is asked again.
    first = next(i for i, turn in enumerate(replanned.trace.turn) if turn > 0.0)
    assert committed.trace.own_velocity[first] == pytest.approx(
        replanned.trace.own_velocity[first])
