"""Tests for the flight layer's dependency-free parts.

`flight.mission` needs MAVSDK and a vehicle, so it is not covered here; these
pin the intruder model and the log format, which is what the golden regression
tests depend on staying stable.
"""

import numpy as np
import pytest

from flight import RunRecorder, VirtualIntruder
from i3dvo import Params, escape_velocity

from .flight_logs import D_OI, INT_POS, INT_VEL, OWN_POS, T, V_TARGET


def test_intruder_reaches_collision_point_on_time():
    intruder = VirtualIntruder([16, 4, -8], [8, 0, -5], time_to_collision=8.0)
    np.testing.assert_allclose(intruder.position(8.0), [8, 0, -5], atol=1e-12)


def test_intruder_starts_where_it_was_placed():
    intruder = VirtualIntruder([16, 4, -8], [8, 0, -5], 8.0)
    np.testing.assert_allclose(intruder.position(0.0), [16, 4, -8], atol=1e-12)


def test_intruder_velocity_is_constant():
    intruder = VirtualIntruder([16, 4, -8], [8, 0, -5], 8.0)
    for t in (0.0, 2.5, 7.9):
        np.testing.assert_array_equal(intruder.state(t)[1], intruder.velocity)


def test_offset_constructor_matches_campaign_naming():
    """`InitPos[13 -2 7]` means 'intruder 13,-2,7 from the collision point'."""
    intruder = VirtualIntruder.offset_from([10, 0, -5], [13, -2, 7], 5.0)
    np.testing.assert_allclose(intruder.start, [23, -2, 2], atol=1e-12)
    np.testing.assert_allclose(intruder.position(5.0), [10, 0, -5], atol=1e-12)


def test_recorder_writes_the_21_column_layout(tmp_path):
    """The golden harness parses this layout; it must not drift."""
    rec = RunRecorder(str(tmp_path), "[1 2 3]")
    for t in (0.0, 0.1):
        rec.add(t, np.ones(3), np.ones(3) * 2, np.ones(3) * 3, np.ones(3) * 4,
                np.ones(3) * 5, 9.0, 1.0, np.ones(3) * 6)

    run_dir = rec.write()
    assert run_dir is not None

    data = np.loadtxt(f"{run_dir}/InitPos[1 2 3]")
    assert data.shape == (2, 21)
    assert data[1, T] == pytest.approx(0.1)
    np.testing.assert_array_equal(data[0, OWN_POS], [1, 1, 1])
    np.testing.assert_array_equal(data[0, INT_POS], [4, 4, 4])
    np.testing.assert_array_equal(data[0, INT_VEL], [5, 5, 5])
    assert data[0, D_OI] == pytest.approx(9.0)
    np.testing.assert_array_equal(data[0, V_TARGET], [6, 6, 6])


def test_recorder_saves_solution_diagnostics(tmp_path):
    """Results/VO are what make a run reproducible after the fact."""
    rec = RunRecorder(str(tmp_path), "[1 2 3]")
    rec.add(0.0, np.zeros(3), np.ones(3), np.zeros(3), np.ones(3) * 9,
            np.zeros(3), 9.0, 1.0, np.ones(3))

    sol = escape_velocity([0, 0, -5], [1, 0, 0], [16, 4, -8],
                          [-1, -0.5, 0.375], Params(d_sens=50.0))
    assert sol.engaged
    rec.note_solution(sol)

    run_dir = rec.write()
    results = np.loadtxt(f"{run_dir}/Results[1 2 3]")
    assert results.shape == (3,)
    assert results[0] == pytest.approx(sol.turn_upper)
    assert results[1] == pytest.approx(sol.turn_lower)
    assert results[2] == pytest.approx(sol.phi)


def test_recorder_ignores_disengaged_solutions(tmp_path):
    """A run that never engaged should not claim diagnostics -- that is what the
    'no trigger' directories in the 2021 campaign look like."""
    rec = RunRecorder(str(tmp_path), "[1 2 3]")
    rec.add(0.0, np.zeros(3), np.ones(3), np.zeros(3), np.ones(3) * 40,
            np.zeros(3), 40.0, 1.0, np.ones(3))

    sol = escape_velocity([0, 0, -5], [1, 0, 0], [16, 4, -8],
                          [-1, -0.5, 0.375], Params(d_sens=1.0))
    assert not sol.engaged
    rec.note_solution(sol)

    run_dir = rec.write()
    assert rec.diagnostics is None
    import os
    assert not os.path.exists(f"{run_dir}/Results[1 2 3]")


def test_recorder_writes_nothing_for_an_empty_run(tmp_path):
    assert RunRecorder(str(tmp_path), "[0 0 0]").write() is None
