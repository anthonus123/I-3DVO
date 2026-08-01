"""The speed ladder: the thesis's contribution #2, generalised to N intruders.

The thesis raises `k` on the ownship's speed until the discriminant of the turn
equation goes positive (Eq 2.30), because under short sensing pure turning has
no solution. `multi.policy.select` searched one sphere and reported an empty
feasible set instead; `speed_gains` is the ladder of spheres.

Two properties carry the weight here and both are pinned below:

* **The default is inert.** `speed_gains=(1.0,)` must return a bit-identical
  `Choice` to the no-keyword call, because the paper's published tables were
  measured before the ladder existed. Equality is asserted, not `allclose`.
* **A larger shell is not a scaled shell.** Each obstacle is a cone with its
  apex at the *intruder's* velocity, so growing the sphere moves it relative to
  every apex. That is the whole reason the speed-up buys anything, and the two
  constructed geometries below are chosen so the gain-1 shell lies entirely
  inside one cone while the gain-2 shell does not.
"""

import numpy as np
import pytest

from multi import build, select
from multi.obstacle import Obstacle, any_contains, blocked_mask
from multi.policy import _LATTICE, _refine

OWN_VELOCITY = np.array([1.0, 0.0, 0.0])
LADDER = (1.0, 2.0, 3.0)


def sample_obstacles(rng, count, d_sens=10.0, rpz=1.0, margin=0.5,
                     collision_course=True):
    """The paper's static feasible-fraction sampling: `count` intruders in range.

    Replicated from `experiment_feasible_fraction`, which does not factor the
    draw out into a callable. Kept identical in form so the encounters this test
    sees are the encounters the measurement saw.

    That draw puts *every* intruder on a collision course -- the relative
    velocity is `u * direction`, exactly along the line of sight -- so it never
    produces an encounter the policy declines to act on. `collision_course=False`
    draws the intruder velocity freely instead, which is the only way to reach
    `select`'s `binding == 0` exit.
    """
    intruders = []
    for _ in range(count):
        direction = rng.normal(size=3)
        direction /= np.linalg.norm(direction)
        separation = rng.uniform(rpz + margin + 0.5, d_sens)
        velocity = (OWN_VELOCITY - rng.uniform(0.8, 2.5) * direction
                    if collision_course else rng.normal(size=3))
        intruders.append((separation * direction, velocity))

    return build(np.zeros(3), OWN_VELOCITY, intruders, rpz, d_sens, margin=margin)


def identical(one, other):
    """Bit-for-bit equality of the five fields that existed before the ladder."""
    return (np.array_equal(one.velocity, other.velocity)
            and one.engaged == other.engaged
            and one.feasible == other.feasible
            and one.turn == other.turn
            and one.binding == other.binding)


# -- the default must not move --------------------------------------------

def test_the_default_gain_is_inert():
    """`select(..., speed_gains=(1.0,))` is the old `select`, exactly.

    Drawn across N = 1 .. 32 and counted, because at small N almost every
    encounter is feasible at once: without the counter this test would pass
    forever while exercising only the happy path, which is the failure mode
    `tests/test_hygiene.py` exists because of.
    """
    rng = np.random.default_rng(20260801)
    seen = {"quiet": 0, "escape": 0, "empty": 0}

    for count in (1, 4, 16, 32):
        for index in range(120):
            obstacles = sample_obstacles(rng, count,
                                         collision_course=bool(index % 2))
            reference = select(OWN_VELOCITY, obstacles)
            explicit = select(OWN_VELOCITY, obstacles, speed_gains=(1.0,))

            assert identical(reference, explicit)
            assert reference.gain == 1.0 and explicit.gain == 1.0

            if not reference.engaged:
                seen["quiet"] += 1
            elif reference.feasible:
                seen["escape"] += 1
            else:
                seen["empty"] += 1

    # All three exits of `select` were actually taken by this sample.
    assert min(seen.values()) > 0, seen


def test_the_ladder_leaves_a_feasible_encounter_untouched():
    """When gain 1 already works, the ladder changes nothing at all.

    This is the lexicographic rule seen from the other side: `k` is raised only
    when the shell below is empty, never to buy a smaller turn.
    """
    rng = np.random.default_rng(4)
    checked = 0

    for _ in range(200):
        obstacles = sample_obstacles(rng, 2)
        plain = select(OWN_VELOCITY, obstacles)
        laddered = select(OWN_VELOCITY, obstacles, speed_gains=LADDER)
        if not (plain.engaged and plain.feasible):
            continue

        assert identical(plain, laddered)
        assert laddered.gain == 1.0
        checked += 1

    assert checked > 50


# -- the constructed case the ladder exists for ---------------------------

def head_on_blocked_shell():
    """A cone that swallows the gain-1 sphere whole, escaped only by turning.

    Cone axis `+x` (the intruder is dead ahead at 2 m, so `alpha = arcsin(1/2)`
    is 30 degrees), apex at the intruder velocity `[-3, 0, 0]`. A velocity on
    the shell of radius `s` subtends at most `arcsin(s/3)` from the axis, so the
    whole shell is inside the cone while `arcsin(s/3) < 30` degrees -- true at
    `s = 1` (19.5 degrees), false at `s = 2` (41.8 degrees). Nothing is
    degenerate: it is a proper cone and the relative velocity closes throughout.

    Because the cone axis *is* the heading, flying faster straight ahead never
    escapes; the escape at gain 2 is a large turn. `crossing_blocked_shell` is
    the opposite case.
    """
    return [Obstacle(np.array([2.0, 0.0, 0.0]), np.array([-3.0, 0.0, 0.0]), rpz=1.0)]


def crossing_blocked_shell():
    """The same cone rotated 90 degrees: escaped by pure speed increase.

    Intruder 2 m off to the left closing at 3 m/s, so the cone axis is `+y` and
    the ownship's heading is perpendicular to it. The gain-1 shell is inside the
    cone for the same `arcsin(1/3) < 30` degrees reason, but at gain 2 the
    heading itself clears it -- `arctan(2/3) = 33.7 > 30` degrees -- because the
    ownship now crosses in front. This is Eq (2.30)'s own case: more speed, no
    turn.
    """
    return [Obstacle(np.array([0.0, 2.0, 0.0]), np.array([0.0, -3.0, 0.0]), rpz=1.0)]


def test_the_ladder_finds_an_escape_where_gain_one_has_none():
    obstacles = head_on_blocked_shell()

    assert blocked_mask(obstacles, _LATTICE).all()        # gain-1 shell is empty
    assert not select(OWN_VELOCITY, obstacles).feasible

    choice = select(OWN_VELOCITY, obstacles, speed_gains=LADDER)

    assert choice.engaged and choice.feasible
    assert choice.gain == 2.0
    assert np.linalg.norm(choice.velocity) == pytest.approx(2.0)   # k * |v_o|
    # The escape is safe against the same test the policy searches with.
    assert not any_contains(obstacles, choice.velocity)


def test_the_smallest_feasible_gain_wins():
    """Lexicographic: gain 3 also clears this geometry, and is not taken."""
    obstacles = head_on_blocked_shell()

    assert select(OWN_VELOCITY, obstacles, speed_gains=(3.0,)).feasible
    assert select(OWN_VELOCITY, obstacles, speed_gains=(2.0, 3.0)).gain == 2.0
    # Order is the caller's; the policy takes the first rung that works.
    assert select(OWN_VELOCITY, obstacles, speed_gains=(3.0, 2.0)).gain == 3.0


def test_a_finer_ladder_is_followed_rung_by_rung():
    """The rungs need not be integers, and the first feasible one is returned.

    `arcsin(k/3)` must exceed the 30 degree half angle, so `k > 1.5` -- and
    `k = 1.5` is exactly tangent, which clears no lattice point.
    """
    obstacles = head_on_blocked_shell()

    choice = select(OWN_VELOCITY, obstacles,
                    speed_gains=(1.0, 1.25, 1.5, 1.75, 2.0))

    assert choice.feasible
    assert choice.gain == 1.75
    assert np.linalg.norm(choice.velocity) == pytest.approx(1.75)
    assert not any_contains(obstacles, choice.velocity)


def test_a_crossing_conflict_is_resolved_by_speed_alone():
    """The gain-1 shell is empty; at gain 2 the escape is the heading itself.

    `_refine`'s bisection assumes `t = 0` is blocked, which holds on the gain-1
    shell because the policy searches only after the current velocity is found
    unsafe. On a higher shell it need not, and the bisection degrades to the
    right answer -- `high` collapses toward zero and the heading comes back --
    rather than needing a special case. Asserted through `_refine` directly and
    through `select`, because the first is the mechanism and the second is the
    behaviour.
    """
    obstacles = crossing_blocked_shell()
    heading = OWN_VELOCITY.copy()

    assert blocked_mask(obstacles, _LATTICE).all()
    assert not any_contains(obstacles, 2.0 * heading)     # faster is already safe

    refined = _refine(heading, np.array([0.0, 0.0, 1.0]), 2.0, obstacles)
    assert float(np.arccos(np.clip(heading @ refined, -1.0, 1.0))) < 1e-3

    choice = select(OWN_VELOCITY, obstacles, speed_gains=LADDER)

    assert choice.feasible
    assert choice.gain == 2.0
    assert choice.turn < 1e-3
    assert not any_contains(obstacles, choice.velocity)


# -- exhausting the ladder is still an honest failure ----------------------

def test_an_unresolvable_encounter_is_reported_not_papered_over():
    """Apex so far out that no rung escapes: `arcsin(3/1000)` is 0.17 degrees."""
    obstacles = [Obstacle(np.array([2.0, 0.0, 0.0]),
                          np.array([-1000.0, 0.0, 0.0]), rpz=1.0)]

    choice = select(OWN_VELOCITY, obstacles, speed_gains=LADDER)

    assert choice.engaged
    assert not choice.feasible
    assert np.array_equal(choice.velocity, OWN_VELOCITY)
    assert choice.turn == 0.0
    assert choice.gain == 1.0


# -- the property the measurement rests on ---------------------------------

def test_the_ladder_only_ever_removes_infeasible_encounters():
    """Infeasible-with-ladder is a subset of infeasible-without.

    True by construction -- gain 1 is the first rung -- but it is what makes the
    two columns of the measured table comparable, and it is cheap to keep
    honest. Drawn at N = 16 and 32, where an empty feasible set is common.
    """
    rng = np.random.default_rng(11)
    without, with_ladder = set(), set()

    for count in (16, 32):
        for index in range(150):
            obstacles = sample_obstacles(rng, count)
            key = (count, index)
            if not select(OWN_VELOCITY, obstacles).feasible:
                without.add(key)
            if not select(OWN_VELOCITY, obstacles, speed_gains=LADDER).feasible:
                with_ladder.add(key)

    assert with_ladder <= without
    assert len(with_ladder) < len(without)      # and it removes some of them
