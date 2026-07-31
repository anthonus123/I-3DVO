"""Tests for the Chapter 2 avoidance law and the Table 2.2 driver.

There is no recorded golden data for Chapter 2 -- `MC_results/` holds only empty
directories -- so the checks here are against the thesis's own stated
properties: the 45 degree floor of Eq (2.32), the elliptical-plane rule of
Section 2.1.2, and the turn-angle agreement of Section 2.4.2 / Figure 2.10.

Those last two are what caught the two places where the archived Matlab cannot
be what produced the published numbers (M4 and M7). They are regression tests
for that reasoning, not decoration.
"""

from dataclasses import replace

import numpy as np
import pytest

from i3dvo.avoidance import ELLIPSE, HYPERBOLA, PLANE
from i3dvo.velocity_obstacle import Params, buffer_velocity, cone
from sim.monte_carlo import COLUMNS, SENSING_DISTANCES, Cell, cell_jobs, format_table
from sim.scenario import sample_encounter
from sim.velocity_obstacle import (METHOD_OPTIMAL, METHOD_TWELVE, _compute_vr,
                                   _round3, escape_velocity_ch2,
                                   is_collision_imminent_ch2, optimal_plane)


def _engagement_states(d_sens, n=40, seed=7):
    """States at the moment each straight-line encounter first comes into range.

    Both vehicles fly their undisturbed courses up to that instant, so this is
    exactly the geometry the law sees on its one and only engagement under the
    dynamic model.
    """
    rng = np.random.default_rng(seed)
    out = []
    for _ in range(n):
        scenario = sample_encounter(rng)
        t = np.arange(0.0, scenario.t_final, scenario.t_step)
        own = scenario.x_own + np.outer(t, scenario.v_own)
        intruder = scenario.x_int + np.outer(t, scenario.v_int)
        separation = np.linalg.norm(intruder - own, axis=1)
        if not (separation < d_sens).any():
            continue
        i = int(np.argmax(separation < d_sens))
        out.append((own[i], scenario.v_own, intruder[i], scenario.v_int))
    return out


# --------------------------------------------------------------------------
# Imminence (collision_detector.m)
# --------------------------------------------------------------------------

def test_round3_is_half_away_from_zero():
    """Matlab rounds half away from zero; numpy rounds half to even."""
    assert _round3(0.0025) == pytest.approx(0.003)
    assert _round3(-0.0025) == pytest.approx(-0.003)
    assert np.round(0.0025, 3) == pytest.approx(0.002)     # numpy: half to even


def test_imminence_requires_a_closing_intruder():
    """Divergence M1: Matlab's third condition, `dot(v_int, D_oi) < 0`.

    Without it a receding intruder still triggers avoidance, because the flown
    imminence test compares |cos| and so fires on relative velocity pointing
    away from the obstacle as well (divergence D7).
    """
    x_own = np.zeros(3)
    x_int = np.array([3.0, 0.0, 0.0])
    v_own = np.array([1.0, 0.0, 0.0])
    alpha_vo, d_oi = 0.3, 3.0

    closing = np.array([-1.0, 0.0, 0.0])
    receding = np.array([2.0, 0.0, 0.0])     # same direction, but pulling away

    assert is_collision_imminent_ch2(x_own, x_int, v_own, closing,
                                     alpha_vo, d_oi, 10.0)
    assert not is_collision_imminent_ch2(x_own, x_int, v_own, receding,
                                         alpha_vo, d_oi, 10.0)


def test_out_of_range_intruder_leaves_velocity_untouched():
    v_own = np.array([1.0, 0.0, 0.0])
    solution = escape_velocity_ch2([-10.0, 0.0, 0.0], v_own,
                                   [50.0, 0.0, 0.0], [-1.0, 0.0, 0.0],
                                   Params(d_sens=10.0))
    assert not solution.engaged
    assert np.allclose(solution.v_target, v_own)


# --------------------------------------------------------------------------
# Eq (2.32) and the 45 degree floor
# --------------------------------------------------------------------------

@pytest.mark.parametrize("d_sens", [10.0, 4.0, 2.0])
def test_hyperbolic_turns_respect_the_45_degree_floor(d_sens):
    """Section 4.3.2 calls I-3DVO over-conservative because Eq (2.32) cannot
    output less than 45 degrees. That floor is the reason the archived Matlab's
    raw first pass (M4) is not reproduced: it emitted 5-45 degree turns."""
    params = Params(d_sens=d_sens)
    seen = 0
    for x_own, v_own, x_int, v_int in _engagement_states(d_sens):
        solution = escape_velocity_ch2(x_own, v_own, x_int, v_int, params,
                                       METHOD_OPTIMAL)
        if solution.engaged and solution.conic in (HYPERBOLA, PLANE):
            seen += 1
            assert abs(solution.turn_angle) >= np.pi / 4 - 1e-12
    assert seen > 0, "no hyperbolic engagements -- the assertion went vacuous"


def test_speed_gain_is_applied_only_by_i3dvo():
    """Divergence M5: both methods compute the gain k, only I-3DVO commands it.

    Contribution 2 of the thesis is precisely this speed increase, so a run
    where the baseline also scaled its speed would not be the comparison
    Table 2.2 claims to make.
    """
    params = Params(d_sens=2.0)
    checked = 0
    for x_own, v_own, x_int, v_int in _engagement_states(2.0):
        baseline = escape_velocity_ch2(x_own, v_own, x_int, v_int, params,
                                       METHOD_TWELVE)
        if baseline.engaged:
            checked += 1
            assert np.linalg.norm(baseline.v_target) == pytest.approx(
                np.linalg.norm(v_own))
    assert checked > 0


def test_speed_gain_fires_under_short_sensing():
    """Contribution 2 must actually be reachable, or the test above is empty."""
    params = Params(d_sens=2.0)
    gains = [escape_velocity_ch2(*state, params, METHOD_OPTIMAL).gain
             for state in _engagement_states(2.0, n=120)]
    assert max(gains) > 1


# --------------------------------------------------------------------------
# Plane selection (Section 2.1.2 / 2.2.1)
# --------------------------------------------------------------------------

def test_baseline_prefers_elliptical_planes():
    """Section 2.1.2: the 3DVO baseline retains only elliptical candidates.

    The archived `twelve_planes` has no such filter, and without it the search
    always wins with a plane that nearly contains the cone axis -- an ~8 degree
    escape that leaves the ownship in the intruder's plane of motion. See M7.
    """
    params = Params(d_sens=10.0)
    checked = 0
    for x_own, v_own, x_int, v_int in _engagement_states(10.0):
        solution = escape_velocity_ch2(x_own, v_own, x_int, v_int, params,
                                       METHOD_TWELVE)
        if not solution.engaged:
            continue

        c = cone(x_own, x_int, params)
        v_buffered, D_vo, d_vo = buffer_velocity(c, v_int, params)
        available = {_compute_vr(c, i * np.pi / 12, x_own, v_own, x_int,
                                 v_buffered, D_vo, d_vo, params,
                                 apply_gain=False).conic for i in range(12)}
        if ELLIPSE in available:
            checked += 1
            assert solution.conic == ELLIPSE

    assert checked > 0


def test_baseline_falls_back_to_hyperbolic_when_no_ellipse_exists():
    """Section 2.4.1 adds hyperbolic sections to the baseline so that it does
    not simply fail under short sensing. Construct a geometry where every
    candidate plane is non-elliptical and check the search still returns."""
    params = Params(d_sens=10.0)
    x_own, v_own = np.zeros(3), np.array([1.0, 0.0, 0.0])
    x_int, v_int = np.array([1.6, 0.0, 0.0]), np.array([-1.0, 0.0, 0.0])

    c = cone(x_own, x_int, params)
    v_buffered, D_vo, d_vo = buffer_velocity(c, v_int, params)
    conics = {_compute_vr(c, i * np.pi / 12, x_own, v_own, x_int, v_buffered,
                          D_vo, d_vo, params, apply_gain=False).conic
              for i in range(12)}
    assert ELLIPSE not in conics, "geometry no longer exercises the fallback"

    solution = escape_velocity_ch2(x_own, v_own, x_int, v_int, params,
                                   METHOD_TWELVE)
    assert solution.engaged
    assert np.all(np.isfinite(solution.v_target))


def test_turn_angles_agree_with_the_baseline_figure_2_10():
    """Section 2.4.2: "for most cases the turn angles computed with the two
    methods are very close, but there are a few cases where a difference of
    about 0.1 rad is observed". Figure 2.10 plots that difference at
    d_sens = 10 m and it stays inside [-0.12, 0.02] rad.

    Section 2.4.2 also raises n_vert to 1000 for this comparison specifically,
    "to allow for finer calculations of turn angles", so this test does too --
    at the Table 2.2 value of 100 the ellipse turn search quantises the angles
    and the agreement is visibly coarser (82% within 0.12 rad, against 93%).

    This is the sharpest quantitative check the thesis offers on plane
    selection, and it is what showed that the unfiltered `twelve_planes` of the
    archived Matlab -- which disagrees by ~0.9 rad -- cannot be what produced
    Figure 2.10.

    Residual, stated rather than hidden: the *shape* reproduces -- most cases
    identical, a handful of outliers near 0.1 rad -- but the tail is fatter than
    the figure's, ~0.28 rad measured against the figure's 0.12.
    """
    params = Params(d_sens=10.0, n_vertices=1000)
    differences = []
    for x_own, v_own, x_int, v_int in _engagement_states(10.0, n=60):
        baseline = escape_velocity_ch2(x_own, v_own, x_int, v_int, params,
                                       METHOD_TWELVE)
        improved = escape_velocity_ch2(x_own, v_own, x_int, v_int, params,
                                       METHOD_OPTIMAL)
        if baseline.engaged and improved.engaged:
            differences.append(abs(baseline.turn_angle) - abs(improved.turn_angle))

    differences = np.abs(np.array(differences))
    assert differences.size > 20
    # Figure 2.10's shape: almost every case identical, a handful of outliers.
    assert np.median(differences) < 0.01
    assert np.mean(differences < 0.12) > 0.9
    assert np.max(differences) < 0.35


def test_optimal_plane_is_singular_for_level_encounters():
    """Divergence D12, restated for Chapter 2: `optimal_plane` divides by
    sin(theta), so a perfectly level encounter collapses to a fixed vertical
    plane regardless of azimuth. Asserted so nobody silently "fixes" it -- the
    Chapter 2 intruder is drawn with z in [-8, 8], so near-level encounters are
    a substantial fraction of the Monte Carlo."""
    with np.errstate(divide="ignore", invalid="ignore"):
        assert optimal_plane(0.0, 0.5) == pytest.approx(np.pi / 2)
        assert optimal_plane(0.0, -0.5) == pytest.approx(np.pi / 2)


# --------------------------------------------------------------------------
# The driver
# --------------------------------------------------------------------------

def test_columns_are_the_three_of_table_2_2():
    assert [name for name, _, _ in COLUMNS] == [
        "3DVO-Kin-Own", "3DVO-Dyn-Own", "I-3DVO-Dyn-Own"]
    assert SENSING_DISTANCES == (10.0, 8.0, 6.0, 4.0, 3.0, 2.0)


def test_columns_at_one_distance_share_a_seed():
    """The three columns must see the same encounters, so their differences are
    paired rather than confounded with sampling noise."""
    jobs = list(cell_jobs(10, Params(), seed=1))
    by_distance = {}
    for d_sens, column, _, _, seed, _gate, _sat in jobs:
        by_distance.setdefault(d_sens, set()).add(seed)

    assert all(len(seeds) == 1 for seeds in by_distance.values())
    assert len({next(iter(s)) for s in by_distance.values()}) == len(by_distance)


def test_wilson_interval_covers_a_zero_cell():
    """n_mc = 500 is small for rates in the low percent; CLAUDE.md requires the
    uncertainty be stated. A zero cell is not evidence of a zero rate."""
    cell = Cell(column="x", d_sens=10.0, n_mc=500, collisions=0,
                degenerate_runs=0, gain_runs=0, min_clearance=2.0)
    low, high = cell.wilson_interval
    assert low == pytest.approx(0.0, abs=1e-12)
    assert 0.005 < high < 0.01

    nine = Cell(column="x", d_sens=2.0, n_mc=500, collisions=9,
                degenerate_runs=0, gain_runs=0, min_clearance=1.2)
    ten = replace(nine, collisions=10)
    low_nine, high_nine = nine.wilson_interval
    low_ten, high_ten = ten.wilson_interval
    assert low_ten < high_nine, "9 vs 10 out of 500 is not a distinguishable difference"


def test_format_table_lays_out_table_2_2():
    cells = [Cell(column=name, d_sens=10.0, n_mc=5, collisions=i,
                  degenerate_runs=0, gain_runs=0, min_clearance=1.0)
             for i, (name, _, _) in enumerate(COLUMNS)]
    rendered = format_table(cells, sensing_distances=(10.0,))

    assert "3DVO-Kin-Own" in rendered
    assert "I-3DVO-Dyn-Own" in rendered
    assert rendered.splitlines()[-1].split() == ["10", "0", "1", "2"]
