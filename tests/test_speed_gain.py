"""Contribution 2 (Eq 2.30), and the offline predictor that stages it.

Two subjects, kept in one file because the second exists to answer the first:

- `sim.experiment_speed_gain` measures WHEN the speed increase fires. Its
  headline is a negative: never, in the Table 2.2 cells where the thesis's
  short-sensing claim is made.
- `aas.predict` decides whether an encounter that WOULD fire it is worth flying
  in SITL. Its two flown-run checks are the only thing standing between a
  staging tool and a plausible-looking fiction, so they are pinned here against
  the numbers `results/aas/sitl/` actually recorded.
"""

from dataclasses import replace

import numpy as np
import pytest

from aas.predict import Staging, fly, stage
from i3dvo import Params
from sim.experiment_speed_gain import (boundary, boundary_ratio,
                                       first_engagement)
from sim.scenario import sample_encounter
from sim.velocity_obstacle import METHOD_OPTIMAL, METHOD_TWELVE

# `escape_velocity` meets a negative discriminant by design here -- that is what
# makes k grow -- so the suite's `error::RuntimeWarning` is relaxed for these.
pytestmark = pytest.mark.filterwarnings("ignore::RuntimeWarning")


# -- when the gain fires --------------------------------------------------

def test_the_gain_never_fires_at_the_sensing_distances_table_2_2_leans_on():
    """d_sens = 4 m is where the thesis reports 0 collisions against 250."""
    params = Params(rpz=1.0, d_sens=4.0, buffer_rate=2.0)
    rng = np.random.default_rng(20260727)

    gains = [first_engagement(sample_encounter(rng), params, METHOD_OPTIMAL)
             for _ in range(60)]
    assert all(g is not None for g in gains)
    assert {g["gain"] for g in gains} == {1}


def test_the_gain_does_fire_at_two_metres():
    params = Params(rpz=1.0, d_sens=2.0, buffer_rate=2.0)
    rng = np.random.default_rng(20260727)

    gains = [first_engagement(sample_encounter(rng), params, METHOD_OPTIMAL)
             for _ in range(60)]
    assert max(g["gain"] for g in gains) > 1
    # And only on the fast intruders: the encounter population runs from 1.00 to
    # 1.73 times the ownship's speed, and the gain picks out the top of it.
    firing = [g["speed_ratio"] for g in gains if g["gain"] > 1]
    quiet = [g["speed_ratio"] for g in gains if g["gain"] == 1]
    assert np.mean(firing) > np.mean(quiet)


def test_a_wider_cone_lowers_the_speed_ratio_the_gain_needs():
    """The trade the boundary measures: `rpz/d_oi` against `|v_int|/|v_own|`."""
    rows = boundary(fractions=[0.2, 0.4, 0.6], ratios=[round(0.1 * i, 2)
                                                       for i in range(2, 60)],
                    buffer_rates=(1.0,))
    thresholds = [row["min_ratio_flight"] for row in rows]

    assert all(t is not None for t in thresholds)
    assert thresholds == sorted(thresholds, reverse=True)


def test_both_implementations_agree_on_where_the_gain_starts():
    """The flight law and the Chapter 2 law are different code; the boundary is
    a property of Eq (2.30), so they must not disagree by much."""
    rows = boundary(fractions=[0.2, 0.3, 0.4, 0.5],
                    ratios=[round(0.1 * i, 2) for i in range(2, 60)],
                    buffer_rates=(2.0,))

    for row in rows:
        assert abs(row["min_ratio_flight"] - row["min_ratio_chapter2"]) <= 0.25


def test_the_optimal_plane_needs_the_gain_less_often_than_twelve_planes():
    """Contribution 1 suppresses the conditions for contribution 2 at 3 m.

    `k` can only grow on a non-elliptical section, and the optimal plane is
    chosen to cut the most nearly circular one there is.
    """
    params = Params(rpz=1.0, d_sens=3.0, buffer_rate=2.0)

    counts = {}
    for method in (METHOD_OPTIMAL, METHOD_TWELVE):
        rng = np.random.default_rng(20260727 + 4)
        answers = [first_engagement(sample_encounter(rng), params, method)
                   for _ in range(120)]
        counts[method] = sum(1 for a in answers if a is not None and a["gain"] > 1)

    assert counts[METHOD_OPTIMAL] == 0
    assert counts[METHOD_TWELVE] > 0


def test_boundary_ratio_interpolates_and_declines():
    rows = boundary(fractions=[0.2, 0.4, 0.6], ratios=[round(0.1 * i, 2)
                                                       for i in range(2, 60)],
                    buffer_rates=(2.0,))

    wide = boundary_ratio(rows, 0.5, buffer_rate=2.0)
    narrow = boundary_ratio(rows, 0.25, buffer_rate=2.0)

    assert wide is not None and narrow is not None
    assert wide < narrow


def test_first_engagement_returns_none_when_nothing_ever_comes_in_range():
    params = Params(rpz=1.0, d_sens=0.5, buffer_rate=2.0)
    rng = np.random.default_rng(1)

    assert first_engagement(sample_encounter(rng), params, METHOD_OPTIMAL) is None


# -- the predictor --------------------------------------------------------

def test_the_staged_intruder_flies_level():
    """`i3dvo_intruder_run` repositions at a fixed altitude, so the vertical
    split survives to the meeting point. A three-dimensional aim would close it
    and put the encounter under D12's guard."""
    _, _, p_int, v_int = stage(Staging(vertical_split_m=0.5))

    assert p_int[2] == pytest.approx(0.5)
    assert v_int[2] == pytest.approx(0.0)


def test_the_staged_intruder_is_actually_on_a_collision_course():
    p_own, v_own, p_int, v_int = stage(Staging())

    horizon = np.arange(0.0, 60.0, 0.02)
    separation = np.linalg.norm((p_int + np.outer(horizon, v_int))
                                - (p_own + np.outer(horizon, v_own)), axis=1)

    assert separation.min() == pytest.approx(0.5, abs=1e-2)


def test_a_slow_intruder_cannot_stage_an_encounter_from_ahead():
    assert stage(Staging(own_speed=2.0, intruder_speed=0.5)) is None
    assert fly(Staging(own_speed=2.0, intruder_speed=0.5))["staged"] is False


# The two flights of 2026-08-01, from `results/aas/sitl/*/verdict.json`. The
# staging azimuths were FOUND BY SEARCH, as the ones whose predicted approach
# bearing matches what each run recorded -- bearing is what selects the conic,
# and the intruder's bearing from the ownship is a different angle. So the
# bearing assertion below is a construction check and cannot fail informatively;
# the conic, the turn and the miss are the predictions.
FLOWN = [
    ("baseline", 18.75, "ellipse", 37.4, 53.2, 4.531),
    ("hyperbola", 0.25, "hyperbola", 0.4, 54.0, 3.334),
]


@pytest.mark.parametrize("name,azimuth,conic,bearing,turn,flown", FLOWN)
def test_the_predictor_reproduces_the_flown_runs(name, azimuth, conic, bearing,
                                                 turn, flown):
    """Tolerances are the ones the 2026-08-01 comparison measured, not aspirations.

    A staging tool that could not call the branch of a flight it has the data
    for has no business choosing the next one. It is still only a staging tool:
    PX4's ~1 m altitude-hold error, wind and EKF2 bias are not modelled, which
    is why the flown `unavoided` (0.774 m, 0.401 m) differs from the commanded
    0.5 m split and is not asserted here.
    """
    result = fly(Staging(azimuth_deg=azimuth), t_final=45.0)

    assert result["engaged"]
    assert result["conic"] == conic
    assert result["approach_bearing_deg"] == pytest.approx(bearing, abs=1.0)
    assert result["turn_deg"] == pytest.approx(turn, abs=3.0)
    assert result["min_separation_flown_m"] == pytest.approx(flown, abs=0.6)


def test_the_predictor_finds_no_gain_at_chapter_3_parameters():
    """rpz = 1 m and two aircraft at 2 m/s: Eq (2.30) cannot fire, at any range."""
    for d_sens in (4.0, 6.0, 8.0, 10.0, 15.0):
        result = fly(replace(Staging(), d_sens=d_sens), t_final=60.0)
        if result.get("engaged"):
            assert result["gain"] == 1


def test_the_candidate_staging_fires_the_gain_and_still_resolves():
    """The encounter `results/chapter2/SPEED_GAIN.md` proposes for SITL."""
    result = fly(Staging(d_sens=10.0, rpz=3.0, own_speed=1.0, intruder_speed=2.0,
                         azimuth_deg=15.0, vertical_split_m=0.8), t_final=60.0)

    assert result["engaged"] and result["gain"] > 1
    assert result["conic"] == "hyperbola"
    # V2, U4, U5 of `results/aas/SITL_CRITERION.md`, applied to a prediction.
    assert result["min_separation_unavoided_m"] < 3.0
    assert result["min_separation_flown_m"] > 3.0
    assert result["min_separation_flown_m"] - result["min_separation_unavoided_m"] >= 1.0
    # And it leaves PX4 time to fly it: the escape step settles in ~1 s.
    assert result["time_to_cpa_s"] > 3.0
