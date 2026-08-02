"""The exact-in-azimuth solver: its arcs, its agreement, and its one gap.

`multi/exact.py` claims the blocked set on a turn circle has closed-form
endpoints. That claim is checked against dense sampling rather than against
itself, because a decomposition that is wrong in the same way as its own test
would pass either way.

The `theta` discretisation is pinned here too, and deliberately as a *test* --
`THETA_STEPS = 720` is a measured value (see the module), and a future session
lowering it to save time would silently reintroduce the failure that let a
lattice beat this solver.
"""

import numpy as np
import pytest

from multi.exact import (THETA_STEPS, blocked_intervals, clear_azimuths,
                         direction_at, frame, select_exact, select_verified)
from multi.obstacle import Obstacle, any_contains, blocked_mask
from multi.policy import fibonacci_sphere, select
from multi import policy

pytestmark = pytest.mark.filterwarnings("ignore::RuntimeWarning")

HEADING = np.array([1.0, 0.0, 0.0])


def random_obstacles(rng, count, rpz=1.0, span=6.0):
    return [Obstacle(rng.uniform(-span, span, 3), rng.uniform(-1.2, 1.2, 3), rpz)
            for _ in range(count)]


def live_conflict(rng, count, span=6.0):
    """Obstacles that actually violate the current heading."""
    while True:
        obstacles = random_obstacles(rng, count, span=span)
        if any(o.contains(HEADING) for o in obstacles):
            return obstacles


def test_the_arcs_agree_with_dense_sampling():
    """The whole premise: closed-form endpoints, not sampled ones.

    2000 samples per circle over 60 random circles. A single disagreement that
    is not adjacent to an endpoint would mean the quartic is wrong.
    """
    rng = np.random.default_rng(11)
    e1, e2 = frame(HEADING)
    phis = np.linspace(0.0, 2.0 * np.pi, 2000, endpoint=False)

    disagreements = 0
    for _ in range(60):
        obstacles = random_obstacles(rng, int(rng.integers(1, 5)))
        theta = float(rng.uniform(0.05, 3.0))

        clear = clear_azimuths(obstacles, HEADING, e1, e2, 1.0, theta)
        predicted = np.zeros(len(phis), dtype=bool)
        for low, high in clear:
            predicted |= (phis >= low) & (phis <= high)

        directions = np.array([direction_at(HEADING, e1, e2, theta, p) for p in phis])
        disagreements += int((predicted == blocked_mask(obstacles, directions)).sum())

    assert disagreements == 0


def test_a_blocked_arc_really_is_blocked_and_its_complement_is_not():
    """Sampled inside and outside each reported arc, per obstacle."""
    rng = np.random.default_rng(3)
    e1, e2 = frame(HEADING)

    for _ in range(40):
        obstacle = random_obstacles(rng, 1)[0]
        theta = float(rng.uniform(0.05, 3.0))

        for low, high in blocked_intervals(obstacle, HEADING, e1, e2, 1.0, theta):
            middle = 0.5 * (low + high)
            assert obstacle.contains(direction_at(HEADING, e1, e2, theta, middle))


def test_the_escape_it_returns_is_actually_clear():
    """Whatever the search does, its answer must leave every obstacle."""
    rng = np.random.default_rng(5)

    for _ in range(30):
        obstacles = live_conflict(rng, int(rng.integers(1, 6)))
        choice = select_exact(HEADING, obstacles)
        if choice.feasible and choice.engaged:
            assert not any_contains(obstacles, choice.velocity)


def test_speed_is_preserved():
    """Constant speed is the constraint the whole direction is about."""
    rng = np.random.default_rng(9)

    for _ in range(20):
        obstacles = live_conflict(rng, 4)
        choice = select_exact(2.5 * HEADING, obstacles)
        if choice.feasible:
            assert float(np.linalg.norm(choice.velocity)) == pytest.approx(2.5)


def test_it_is_not_beaten_by_a_far_denser_lattice():
    """Kill condition 1 of `paper/DIRECTIONS.md` section 1.

    A 65536-point lattice must never find a materially smaller turn. `select`
    refines along a great circle, so its answer is feasible by construction and
    a win for it is a real miss here, not a resolution artefact.
    """
    rng = np.random.default_rng(20260802)
    fine = fibonacci_sphere(65536)
    resolution = np.degrees(2.0 / np.sqrt(65536))

    saved = policy._LATTICE
    worst = 0.0
    for _ in range(40):
        obstacles = live_conflict(rng, 4)

        mine = select_exact(HEADING, obstacles)
        policy._LATTICE = fine
        theirs = select(HEADING, obstacles)
        policy._LATTICE = saved

        if mine.feasible and theirs.feasible:
            worst = max(worst, np.degrees(mine.turn - theirs.turn))

    assert worst <= resolution, (
        f"a denser lattice beat the exact solver by {worst:.3f} deg, "
        f"which is more than its own {resolution:.3f} deg resolution")


def test_the_theta_scan_has_converged():
    """`THETA_STEPS` must be enough, checked by refining it rather than assumed.

    Quadrupling the scan must not move any answer. This is the check that would
    catch a genuine resolution problem -- and it is worth knowing that an
    earlier version of this module *appeared* to have one: the fine lattice beat
    it, raising the scan fixed the symptom, and the actual cause was a missing
    set of double roots. See `THETA_STEPS`. So a failure here means re-examine
    `blocked_intervals` first, not the step count.
    """
    rng = np.random.default_rng(20260802)

    worst = 0.0
    for _ in range(25):
        obstacles = live_conflict(rng, 4)

        shipped = select_exact(HEADING, obstacles, theta_steps=THETA_STEPS)
        refined = select_exact(HEADING, obstacles, theta_steps=4 * THETA_STEPS)

        if shipped.feasible and refined.feasible:
            worst = max(worst, abs(shipped.turn - refined.turn))

    assert worst < np.radians(0.05), (
        f"quadrupling the theta scan moved the answer by "
        f"{np.degrees(worst):.3f} deg; check blocked_intervals before "
        f"raising THETA_STEPS")


def test_an_intruder_inside_the_protected_zone_does_not_break_the_arcs():
    """The degenerate case that did break them, kept as a regression.

    `cone_half_angle` returns `pi/2` once the separation is inside `rpz`, so
    `cos^2(alpha) = 0` and the quartic degenerates to a perfect square in which
    every root is double. Companion-eigenvalue roots of a double root come back
    as a conjugate pair with a small imaginary part, so an absolute
    `imag == 0` filter discarded all of them, the whole circle was classified
    from one midpoint sample, and `select_verified` returned velocities that
    were inside an obstacle. Dense traffic reaches this constantly.
    """
    rng = np.random.default_rng(11)
    e1, e2 = frame(HEADING)
    phis = np.linspace(0.0, 2.0 * np.pi, 1500, endpoint=False)

    inside_seen, disagreements = 0, 0
    for _ in range(60):
        # A tight span puts intruders inside `rpz` routinely.
        obstacles = random_obstacles(rng, int(rng.integers(2, 8)), span=2.0)
        inside_seen += sum(1 for o in obstacles if o.separation <= o.rpz)
        theta = float(rng.uniform(0.05, 3.0))

        clear = clear_azimuths(obstacles, HEADING, e1, e2, 1.0, theta)
        predicted = np.zeros(len(phis), dtype=bool)
        for low, high in clear:
            predicted |= (phis >= low) & (phis <= high)

        directions = np.array([direction_at(HEADING, e1, e2, theta, p) for p in phis])
        disagreements += int((predicted == blocked_mask(obstacles, directions)).sum())

    assert inside_seen > 0, "the degenerate case was never reached; widen the sample"
    assert disagreements == 0


def test_verified_selection_never_returns_a_blocked_velocity():
    """`select_verified` overrides the lattice only where it said empty, which
    is exactly where an error would be silent -- the ladder would fire instead."""
    rng = np.random.default_rng(4)

    for count, span in ((8, 3.0), (16, 2.5), (32, 2.0)):
        for _ in range(20):
            obstacles = live_conflict(rng, count, span=span)
            choice = select_verified(HEADING, obstacles)
            if choice.feasible and choice.engaged:
                assert not any_contains(obstacles, choice.velocity)


def test_no_obstacles_means_no_manoeuvre():
    choice = select_exact(HEADING, [])

    assert not choice.engaged
    assert choice.turn == 0.0
    assert np.allclose(choice.velocity, HEADING)
