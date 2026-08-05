"""The direction experiment's arms must not disturb the law they measure.

The identity test below is the one that matters: `uniform` at `w = 0.5` is
algebraically Eq (2.32), so it must be bit-identical to the unpatched law. An
earlier version of the experiment patched `ellipse_turns`, which sits upstream
of `_select_ellipse_turn`'s dead-band, and so changed which side of the conic
was selected as well as how far it turned. This test fails on that version.
"""

import numpy as np
import pytest

from i3dvo.velocity_obstacle import Params
from sim.experiment_direction import (fold_clock, install, raw_from_eq232,
                                      sample_population, turns_without_dynamics)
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


def patched_outcomes(arm, population, d_sens, w=0.0):
    install(arm, GRID, w)
    params = Params(rpz=1.0, n_vertices=100, d_sens=d_sens)
    runs = [simulate(s, params, model=DYNAMIC) for s in population]
    return [(r.collided, round(r.min_separation, 12)) for r in runs]


@pytest.mark.parametrize("d_sens", [3.0, 10.0])
def test_eq232_arm_is_the_unpatched_law(d_sens):
    """The baseline arm must be the identity, not a reimplementation."""
    population = sample_population(30, d_sens)
    reference = unpatched_outcomes(population, d_sens)
    assert patched_outcomes("eq232", population, d_sens) == reference


@pytest.mark.parametrize("d_sens", [3.0, 10.0])
def test_uniform_at_half_is_eq232(d_sens):
    """`(1-w)raw + w*bound*pi/2` at `w = 0.5` is Eq (2.32) exactly.

    This is what validates the wrapper's `v_target` rebuild, including the
    speed-up gain: it goes through the full re-magnitude path and must still
    land on the law's own answer.
    """
    population = sample_population(30, d_sens)
    reference = unpatched_outcomes(population, d_sens)
    assert patched_outcomes("uniform", population, d_sens, w=0.5) == reference


def test_eq232_inversion_is_exact():
    for turn in (0.3, -0.3, 1.2, -1.5, np.pi / 2, -np.pi / 2):
        raw, bound = raw_from_eq232(turn)
        assert abs((raw + bound * np.pi / 2) / 2 - turn) < 1e-15


def test_clock_folds_through_the_horizontal_mirror():
    assert fold_clock(120.0) == pytest.approx(60.0)
    assert fold_clock(-120.0) == pytest.approx(-60.0)
    assert fold_clock(45.0) == pytest.approx(45.0)
    assert fold_clock(200.0) == pytest.approx(-20.0)


def test_dynamics_free_turns_match_the_simulated_ones():
    """Calibration skips the dynamics; it may not skip agreement with them."""
    d_sens = 4.0
    population = sample_population(40, d_sens)
    install("eq232", GRID, 0.0)

    fast = turns_without_dynamics(population, d_sens)

    params = Params(rpz=1.0, n_vertices=100, d_sens=d_sens)
    from sim.experiment_direction import COMMANDED
    full = []
    for scenario in population:
        COMMANDED.clear()
        simulate(scenario, params, model=DYNAMIC)
        full.extend(COMMANDED)

    assert abs(float(np.median(fast)) - float(np.median(full))) < 0.05


def test_population_is_the_baselines_population():
    """A different seed per distance, as `monte_carlo.cell_jobs` gives it."""
    rng = np.random.default_rng(20260727 + 4)      # index of 3.0 m
    expected = sample_encounter(rng)
    got = sample_population(1, 3.0)[0]
    assert np.allclose(got.x_int, expected.x_int)
    assert np.allclose(got.v_int, expected.v_int)
