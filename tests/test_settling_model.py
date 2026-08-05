"""Tests for the table-free `t_settle`.

The reference is `results/chapter2/settling_table.json`, measured from the full
21-state model. These pin the two properties the write-up in
`results/chapter2/SETTLING_MODEL.md` rests on: that the analytic poles are the
closed loop's, and that the reduced model reproduces the measured grid.
"""

import json
import os

import numpy as np
import pytest

from sim.experiment_anisotropy import escape
from sim.settling_model import (dominant_residue, horizontal_poles, response,
                                small_signal_settle, vertical_pole)

TABLE = os.path.join("results", "chapter2", "settling_table.json")
TURNS = tuple(range(5, 91, 5))
CLOCKS = tuple(range(-90, 91, 15))


@pytest.fixture(scope="module")
def grid():
    if not os.path.exists(TABLE):
        pytest.skip(f"{TABLE} not present")
    held = json.load(open(TABLE))
    assert held["key"]["turns"] == list(TURNS)
    assert held["key"]["clocks"] == list(CLOCKS)
    assert held["key"]["saturation"] == 3.0
    assert held["key"]["tolerance"] == 0.1
    return np.array(held["grid"])


def test_poles_match_the_numerical_linearisation():
    """Hand-derived roots against the closed loop's own spectrum.

    The reference values come from differencing the discrete closed-loop map of
    the full 21-state model about hover; agreement to 0.03 /s is the evidence
    that the cubic is the cascade's and not an idealisation of it.
    """
    poles = horizontal_poles()
    assert poles[0] == pytest.approx(-0.9959, abs=3e-3)
    assert poles[1] == pytest.approx(-3.4963, abs=4e-2)
    assert vertical_pole() == pytest.approx(-4.6667, abs=2e-2)
    # Dominant mode's share of a step from steady flight -- derived, not fitted.
    assert dominant_residue() == pytest.approx(1.4126, abs=1e-3)


def test_small_signal_closed_form_matches_the_measured_grid(grid):
    """Where the velocity loop never clamps, the closed form is the answer."""
    checked = 0
    for i, turn in enumerate(TURNS):
        for j, clock in enumerate(CLOCKS):
            dv = escape(turn, clock) - np.array([1.0, 0.0, 0.0])
            if abs(dv[2]) > 0.05 or np.hypot(dv[0], dv[1]) < 0.15:
                continue        # a horizontal escape, and past the 0.1 tolerance
            predicted = small_signal_settle(np.hypot(dv[0], dv[1]))
            if predicted is None:
                continue        # saturated: the closed form is a bound there
            assert predicted == pytest.approx(grid[i, j], abs=0.05)
            checked += 1
    assert checked >= 4


def test_small_signal_declines_to_answer_once_saturated():
    """`sat/kpv = 0.4286` m/s per axis; past it the splice is not a prediction."""
    assert small_signal_settle(0.40) is not None
    assert small_signal_settle(0.45) is None


def test_reduced_model_reproduces_the_measured_grid(grid):
    """RMS 0.020 s over all 234 cells, worst cell 0.175 s."""
    predicted = np.array([[response(escape(t, c)) for c in CLOCKS]
                          for t in TURNS])
    assert not np.any(predicted == None)        # noqa: E711 -- object array
    predicted = predicted.astype(float)

    error = predicted - grid
    assert np.sqrt((error ** 2).mean()) < 0.03
    assert np.abs(error).max() < 0.20
    assert (np.abs(error) <= 0.05).sum() >= 220


def test_reduced_model_reports_none_when_it_has_not_settled():
    """The horizon doubles as `t_cpa`: the caller only needs 'in time or not'."""
    assert response(escape(90, 0), t_max=1.0) is None
    assert response(escape(90, 0), t_max=6.0) == pytest.approx(2.41, abs=0.1)


def test_reduced_model_covers_what_the_table_cannot(grid):
    """The grid is measured at `v0 = [1,0,0]`; the model takes any cruise speed.

    Chapter 2's own scaling note (D6) says the law is not scale-free, so a
    settling time taken at 1 m/s must not be reused at 2 m/s. Same turn, twice
    the speed, is twice the velocity change and takes measurably longer.
    """
    slow = response(escape(60, 0), v0=(1.0, 0.0, 0.0))
    fast = response(2.0 * escape(60, 0), v0=(2.0, 0.0, 0.0))
    assert slow == pytest.approx(grid[TURNS.index(60), CLOCKS.index(0)], abs=0.05)
    assert fast > slow + 0.3
