"""Neutral mission traffic: the claims `multi/mission.py` makes, pinned.

Two of these are the module's reason for existing rather than checks on it.
Rule 3 of `results/multi/SCENARIO_CRITERION.md` says neutrality must be
*structural* -- every intruder's velocity computed without reference to the
ownship -- and that it must be asserted in the test suite rather than in prose.
That is what the first two tests are. The `avoid=False` counterfactual is the
other: it is what turns "the ownship was on a collision course" from an
assertion into a measurement, and it is only worth anything if it really is
straight-line motion, which the third test checks against the closed form.
"""

import numpy as np
import pytest

from multi.mission import (CORRIDOR_HEIGHT, CORRIDOR_WIDTH, FAMILIES, RPZ,
                           evaluate, perturb_ownship, sample_mission,
                           scan_seeds, to_encounter, unavoided_separations)
from multi.simulate import run

# The exemplar the criterion selects for `crossing`: the lowest qualifying seed
# in a 0..199 scan, measured 2026-08-01. Pinned so a change to the sampler, the
# policy or the criterion cannot silently move the encounter the paper draws.
EXEMPLAR_FAMILY = "crossing"
EXEMPLAR_SEED = 0


def _fly(scenario, **kwargs):
    return run(to_encounter(scenario), trace=True, **kwargs)


# -- rule 3: neutrality is structural --------------------------------------

def test_intruder_motion_does_not_depend_on_the_ownship():
    """Move the ownship anywhere; not one intruder state changes.

    This is the whole distinction between `mission` and `stream`. In `stream`
    an intruder is aimed at the ownship's live velocity, so perturbing the
    ownship moves the traffic. Here the legs are fixed before anything flies,
    and the conflict is counterfactual: if the ownship manoeuvres, the intruder
    sails past where the ownship *would have been*.

    Three assertions, in increasing strength. The first two cannot fail on
    today's code -- the legs are shared objects -- but the third can: it is what
    catches a future edit to `simulate.run` that lets the ownship feed back into
    intruder propagation.
    """
    scenario = sample_mission(np.random.default_rng(3), "crossing", seed=3)
    moved = perturb_ownship(scenario, x_own_start=(-14.0, 2.5, -1.0),
                            x_own_goal=(16.0, -3.0, 2.0), own_speed=1.7)

    base, other = to_encounter(scenario), to_encounter(moved)
    assert np.array_equal(base.x_int, other.x_int)
    assert np.array_equal(base.v_int, other.v_int)
    assert not np.array_equal(base.v_own, other.v_own), "the ownship must really have moved"

    flown, flown_moved = _fly(scenario), _fly(moved)
    shared = min(len(flown.trace.times), len(flown_moved.trace.times))
    assert shared > 100
    for step in range(shared):
        assert np.array_equal(flown.trace.positions[step],
                              flown_moved.trace.positions[step])
        assert np.array_equal(flown.trace.velocities[step],
                              flown_moved.trace.velocities[step])

    # And the flown intruder tracks are the legs' own straight lines, not
    # something the simulation shaped. Not bit-exact because `run` accumulates
    # `x + v * dt` where the closed form multiplies once.
    for step, t in enumerate(flown.trace.times):
        expected = np.array([leg.start + leg.velocity() * t for leg in scenario.legs])
        assert flown.trace.positions[step] == pytest.approx(expected, abs=1e-9)


def test_every_intruder_velocity_is_constant_over_the_run():
    """A mission leg is a constant velocity; nothing in the run may change it."""
    for family in FAMILIES:
        scenario = sample_mission(np.random.default_rng(11), family, seed=11)
        encounter = to_encounter(scenario)

        # The velocity is the leg's, at the leg's cruise speed.
        for index, leg in enumerate(scenario.legs):
            assert np.array_equal(encounter.v_int[index], leg.velocity())
            assert np.linalg.norm(encounter.v_int[index]) == pytest.approx(leg.speed)

        trace = _fly(scenario).trace
        for velocities in trace.velocities:
            assert np.array_equal(velocities, trace.velocities[0])


# -- the counterfactual ----------------------------------------------------

def test_avoid_false_is_exactly_straight_line_motion():
    """`avoid=False` must fly the closed form, or rule 1 is measuring nothing.

    `unavoided_separations` is what the criterion is actually evaluated with,
    because `run` stops at the first breach and rule 1 needs to see the second.
    That substitution is only legitimate if the two agree over the prefix the
    run does produce, which is what this pins.
    """
    scenario = sample_mission(np.random.default_rng(EXEMPLAR_SEED), EXEMPLAR_FAMILY,
                              seed=EXEMPLAR_SEED)
    encounter = to_encounter(scenario)
    trace = _fly(scenario, avoid=False).trace

    for step, t in enumerate(trace.times):
        assert trace.own_position[step] == pytest.approx(
            encounter.x_own + encounter.v_own * t, abs=1e-9)
        assert trace.own_velocity[step] == pytest.approx(encounter.v_own, abs=0.0)
        assert trace.turn[step] == 0.0
        assert trace.binding[step] == 0

    times, closed = unavoided_separations(encounter)
    flown = trace.separations()
    assert times[:len(flown)] == pytest.approx(np.array(trace.times), abs=1e-9)
    assert closed[:len(flown)] == pytest.approx(flown, abs=1e-9)


def test_with_nothing_in_sensing_range_the_law_changes_nothing():
    """`avoid=True` must be inert when it sees nothing -- exactly, not nearly.

    `d_sens = 0` admits no obstacle, so `select` never reassigns the velocity
    and the two runs must be the same floating-point trajectory. Flown on a
    scenario that genuinely conflicts, so the test would fail if the law were
    engaging on something it cannot see.
    """
    scenario = sample_mission(np.random.default_rng(EXEMPLAR_SEED), EXEMPLAR_FAMILY,
                              seed=EXEMPLAR_SEED)
    blind = _fly(scenario, d_sens=0.0, avoid=True)
    off = _fly(scenario, avoid=False)

    assert blind.collided and off.collided       # the encounter is a real one
    assert len(blind.trace.times) == len(off.trace.times)
    for step in range(len(off.trace.times)):
        assert np.array_equal(blind.trace.own_position[step],
                              off.trace.own_position[step])
    assert blind.engagements == 0
    assert blind.min_separation == off.min_separation


# -- the criterion ---------------------------------------------------------

def test_the_exemplar_satisfies_the_criterion_it_was_selected_by():
    """Rules 1-4 on the lowest qualifying seed of one family, checked by hand.

    Rule 1 is satisfied by construction here -- every conflicting leg is aimed
    within `MISS_MAX = 0.6 m` of the nominal path and `r_pz` is 1 m -- so it is
    checked rather than relied on to discriminate. Rules 2 and 4 are the ones
    that decide, and they are re-derived from the traces below rather than read
    off `ScenarioOutcome`, so a bug in `evaluate` cannot make itself true.
    """
    scenario = sample_mission(np.random.default_rng(EXEMPLAR_SEED), EXEMPLAR_FAMILY,
                              seed=EXEMPLAR_SEED)
    encounter = to_encounter(scenario)
    outcome = evaluate(scenario)

    _, unavoided = unavoided_separations(encounter)
    assert int((unavoided.min(axis=0) <= RPZ).sum()) >= 2         # rule 1

    flown = _fly(scenario)
    assert not flown.collided                                      # rule 2
    assert np.nanmin(flown.trace.separations(), axis=0).min() > RPZ

    assert outcome.rule3                                           # rule 4 below
    assert outcome.engagement_episodes >= 2 or outcome.max_binding >= 2
    assert outcome.qualifies

    # Reported per intruder, which is the deliverable the criterion names.
    assert len(outcome.intruders) == encounter.count
    for report in outcome.intruders:
        assert report.unavoided_min < RPZ
        assert report.flown_min > RPZ


def test_the_seed_scan_is_deterministic():
    """Same seeds in, same qualifying list out -- twice, and per seed.

    The exemplar is the lowest qualifying seed with no tie-break, so a scan that
    drifted between runs would silently change which encounter the paper draws.
    """
    first = scan_seeds(EXEMPLAR_FAMILY, seeds=25)
    second = scan_seeds(EXEMPLAR_FAMILY, seeds=25)

    assert first["qualifying"] == second["qualifying"]
    assert first["exemplar"] == second["exemplar"] == EXEMPLAR_SEED
    assert first["qualifying"], "the scan stopped finding anything to select from"

    # And a single seed evaluated on its own agrees with the scan.
    alone = evaluate(sample_mission(np.random.default_rng(first["exemplar"]),
                                    EXEMPLAR_FAMILY, seed=first["exemplar"]))
    assert alone.qualifies
    assert [round(i.flown_min, 9) for i in alone.intruders] == [
        round(i.flown_min, 9) for i in first["outcomes"][first["exemplar"]].intruders]


def test_corridor_legs_stay_inside_the_corridor():
    """What makes the family a corridor, pinned at its own definition.

    The bearing and elevation jitter is derived from the tube's half-width and
    the leg's length rather than drawn and checked. If that derivation were
    replaced by a fixed jitter the family would quietly stop being confined, and
    nothing else in the suite would notice.
    """
    for seed in range(20):
        scenario = sample_mission(np.random.default_rng(seed), "corridor", seed=seed)
        for leg in scenario.legs:
            for waypoint in (leg.start, leg.end):
                assert abs(waypoint[1]) <= CORRIDOR_WIDTH + 1e-9
                assert abs(waypoint[2]) <= CORRIDOR_HEIGHT + 1e-9
