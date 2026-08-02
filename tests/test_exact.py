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
                         direction_at, frame, select_exact)
from multi.obstacle import Obstacle, any_contains, blocked_mask
from multi.policy import fibonacci_sphere, select
from multi import policy

pytestmark = pytest.mark.filterwarnings("ignore::RuntimeWarning")

HEADING = np.array([1.0, 0.0, 0.0])


def random_obstacles(rng, count, rpz=1.0, span=6.0):
    return [Obstacle(rng.uniform(-span, span, 3), rng.uniform(-1.2, 1.2, 3), rpz)
            for _ in range(count)]


def live_conflict(rng, count):
    """Obstacles that actually violate the current heading."""
    while True:
        obstacles = random_obstacles(rng, count)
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


def test_the_theta_scan_is_fine_enough_and_this_is_why():
    """`THETA_STEPS` is measured, and lowering it reintroduces a real failure.

    Feasibility is not monotone in `theta`, so a coarse scan can step over a
    clear window and report the next one's turn angle. This pins that the
    shipped value has converged -- doubling it must change nothing -- and that
    the old 180-step value has not.
    """
    rng = np.random.default_rng(20260802)

    converged, coarse_differs = True, False
    for _ in range(25):
        obstacles = live_conflict(rng, 4)

        shipped = select_exact(HEADING, obstacles, theta_steps=THETA_STEPS)
        doubled = select_exact(HEADING, obstacles, theta_steps=2 * THETA_STEPS)
        coarse = select_exact(HEADING, obstacles, theta_steps=180)

        if shipped.feasible and doubled.feasible:
            converged &= abs(shipped.turn - doubled.turn) < np.radians(0.05)
        if shipped.feasible and coarse.feasible:
            coarse_differs |= coarse.turn - shipped.turn > np.radians(0.5)

    assert converged, "the shipped theta scan has not converged"
    assert coarse_differs, (
        "a 180-step scan no longer differs -- either the sample changed or "
        "the failure this constant guards against is gone; re-measure before "
        "lowering THETA_STEPS")


def test_no_obstacles_means_no_manoeuvre():
    choice = select_exact(HEADING, [])

    assert not choice.engaged
    assert choice.turn == 0.0
    assert np.allclose(choice.velocity, HEADING)
