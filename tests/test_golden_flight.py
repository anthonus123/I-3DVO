"""Regression tests: the port must reproduce the recorded flight-test values.

This is the validation gate from CLAUDE.md made executable. The August 2021
logs record, per run, the [turn_upper, turn_lower, phi] the airborne code
computed and the 400-point velocity-obstacle curve it drew. The port has to
reproduce them bit-for-bit, not approximately.

Skipped entirely when the logs are not reachable (set I3DVO_FLIGHT_LOGS).
"""

import json
import os

import numpy as np
import pytest

from i3dvo import Params, escape_velocity

from .flight_logs import discover

MANIFEST = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                        "golden_manifest.json")

# Exact means exact: these are deterministic float computations replayed on
# recorded inputs, so anything above rounding noise is a real divergence.
TOLERANCE = 1e-9


def _manifest():
    with open(MANIFEST) as fh:
        return json.load(fh)


def _logs_by_name():
    return {(log.day, log.run): log for log in discover()}


REPRODUCIBLE = [e for e in _manifest() if e["status"] == "exact"]


@pytest.fixture(scope="module")
def logs():
    found = _logs_by_name()
    if not found:
        pytest.skip("flight logs unavailable; set I3DVO_FLIGHT_LOGS")
    return found


@pytest.mark.parametrize("entry", REPRODUCIBLE,
                         ids=[f"{e['day'][-6:].strip()}-{e['run'][:22]}"
                              for e in REPRODUCIBLE])
def test_reproduces_recorded_turn_angles(entry, logs):
    """The three logged scalars must come back exactly."""
    log = logs.get((entry["day"], entry["run"]))
    if log is None:
        pytest.skip(f"run missing: {entry['run']}")

    np.seterr(all="ignore")
    params = Params(rpz=1.0, d_sens=1e9, buffer_rate=entry["buffer_rate"])
    sol = escape_velocity(*log.step(entry["row"]), params)

    assert sol.engaged
    assert sol.conic == entry["conic"]
    assert sol.turn_upper == pytest.approx(log.golden[0], abs=TOLERANCE)
    assert sol.turn_lower == pytest.approx(log.golden[1], abs=TOLERANCE)
    assert sol.phi == pytest.approx(log.golden[2], abs=TOLERANCE)


@pytest.mark.parametrize("entry", REPRODUCIBLE,
                         ids=[f"{e['day'][-6:].strip()}-{e['run'][:22]}"
                              for e in REPRODUCIBLE])
def test_reproduces_recorded_vo_curve(entry, logs):
    """All 400 logged velocity-obstacle samples must come back exactly.

    Stronger than the scalar test: it pins the conic-section formula itself,
    including the sign convention carried over from the Jenie [27] correction.
    """
    log = logs.get((entry["day"], entry["run"]))
    if log is None:
        pytest.skip(f"run missing: {entry['run']}")
    if log.vo_curve is None or log.vo_curve.shape != (400,):
        pytest.skip("no VO curve recorded for this run")

    np.seterr(all="ignore")
    params = Params(rpz=1.0, d_sens=1e9, buffer_rate=entry["buffer_rate"])
    sol = escape_velocity(*log.step(entry["row"]), params)

    assert sol.vo_curve is not None
    np.testing.assert_allclose(sol.vo_curve, log.vo_curve,
                               rtol=0, atol=TOLERANCE)


def test_manifest_matches_available_logs(logs):
    """Guard against the manifest silently drifting from the log directory."""
    known = {(e["day"], e["run"]) for e in _manifest()}
    assert set(logs) == known, (
        "flight-log directory changed; rerun tests/make_manifest.py")


def test_reproducible_count_is_not_regressing(logs):
    """47 of 66 recorded runs reproduce exactly: 18 real flights (Aug 17) and
    29 Gazebo SITL runs. The rest are the runs the campaign itself annotated
    'no trigger' / 'did not engage' / 'weird'."""
    assert len(REPRODUCIBLE) == 47


def test_buffer_rate_splits_flights_from_simulations(logs):
    """The w=1 vs w=2 discrepancy is not random -- it tracks the calendar.

    Every Gazebo run (Aug 31 - Sep 3, after the campaign) reproduces at w=2,
    matching the archived source. Most Aug 17 flights need w=1. Together with
    the git history -- the flight script was edited 2021-08-18, the day after
    the last flight -- this says the buffer constant was changed post-campaign
    and the surviving source is not what flew.
    """
    sim = {e["buffer_rate"] for e in REPRODUCIBLE if e["day"] == "IRIS"}
    assert sim == {2.0}

    flight = [e["buffer_rate"] for e in REPRODUCIBLE if e["day"] != "IRIS"]
    assert flight.count(1.0) == 13
    assert flight.count(2.0) == 5
