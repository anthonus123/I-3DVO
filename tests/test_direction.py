"""The direction experiment's arm must not disturb the law it measures.

`test_eq232_arm_is_the_unpatched_law` is the one that matters: the baseline arm
goes through the full wrapper -- including the `v_target` rebuild and the
speed-up gain -- and must land bit-exactly on the law's own answer. An earlier
version of the experiment patched `ellipse_turns`, which sits upstream of
`_select_ellipse_turn`'s dead-band, and so changed which side of the conic was
selected as well as how far it turned. This test fails on that version.

The `w = 0.5` identity test that previously stood alongside it went with the
`uniform` arm, removed 2026-08-05.
"""

import numpy as np
import pytest

from i3dvo.velocity_obstacle import Params
from sim.experiment_direction import (fold_clock, install, raw_from_eq232,
                                      sample_population)
from sim.integrator import DYNAMIC, simulate
from sim.scenario import sample_encounter

GRID = np.zeros((18, 13))


def unpatched_outcomes(population, d_sens):
    import sim.velocity_obstacle as vo
    original = vo._compute_vr
    params = Params(rpz=1.0, n_vertices=100, d_sens=d_sens)
    try_free = [simulate(s, params, model=DYNAMIC) for s in population]
    assert vo._compute_vr is original
    return [(r.collided, round(r.min_separation, 12)) for r in try_free]


def patched_outcomes(arm, population, d_sens):
    install(arm, GRID)
    params = Params(rpz=1.0, n_vertices=100, d_sens=d_sens)
    runs = [simulate(s, params, model=DYNAMIC) for s in population]
    return [(r.collided, round(r.min_separation, 12)) for r in runs]


@pytest.mark.parametrize("d_sens", [3.0, 10.0])
def test_eq232_arm_is_the_unpatched_law(d_sens):
    """The baseline arm must be the identity, not a reimplementation."""
    population = sample_population(30, d_sens)
    reference = unpatched_outcomes(population, d_sens)
    assert patched_outcomes("eq232", population, d_sens) == reference


def test_eq232_inversion_is_exact():
    for turn in (0.3, -0.3, 1.2, -1.5, np.pi / 2, -np.pi / 2):
        raw, bound = raw_from_eq232(turn)
        assert abs((raw + bound * np.pi / 2) / 2 - turn) < 1e-15


def test_clock_folds_through_the_horizontal_mirror():
    assert fold_clock(120.0) == pytest.approx(60.0)
    assert fold_clock(-120.0) == pytest.approx(-60.0)
    assert fold_clock(45.0) == pytest.approx(45.0)
    assert fold_clock(200.0) == pytest.approx(-20.0)


def test_population_is_the_baselines_population():
    """A different seed per distance, as `monte_carlo.cell_jobs` gives it."""
    rng = np.random.default_rng(20260727 + 4)      # index of 3.0 m
    expected = sample_encounter(rng)
    got = sample_population(1, 3.0)[0]
    assert np.allclose(got.x_int, expected.x_int)
    assert np.allclose(got.v_int, expected.v_int)
