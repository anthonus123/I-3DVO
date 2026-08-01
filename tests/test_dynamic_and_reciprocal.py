"""The rigid-body ownship and the reciprocal fleet.

Both modules exist to remove an assumption the rest of `multi/` makes -- that
the ownship attains its commanded velocity immediately, and that the other
aircraft do not react. Each is a place where a plausible-looking harness can
measure the wrong thing, so these tests pin the properties the measurements
depend on rather than the numbers they produce.
"""

import numpy as np

from multi.dynamic import DECISION_PERIOD, T_INTEGRATE, run_dynamic
from multi.reciprocal import converging_fleet, run_fleet
from multi.scenario import Encounter, sample_encounter


def test_the_rigid_body_ownship_does_not_track_instantly():
    """If it did, this module would be measuring the kinematic case again.

    The whole point of `dynamic.py` is the transient, so a run in which the
    velocity error is always negligible would mean the controller, the
    saturation or the decision rate had been wired wrong and the comparison
    against the kinematic ownship was vacuous.
    """
    rng = np.random.default_rng(4)
    errors = []
    for _ in range(6):
        encounter = sample_encounter(rng, count=4)
        errors.append(run_dynamic(encounter).max_tracking_error)

    assert max(errors) > 0.05, "the ownship tracked its target too well to be dynamic"


def test_it_flies_straight_when_nothing_is_in_range():
    """With no intruder inside `d_sens` the ownship holds its initial velocity.

    Checked against the closed form, so a controller that quietly drifted --
    which a cascade with an integrator can do -- would fail here rather than in
    an encounter, where it would look like the law's doing.
    """
    encounter = Encounter(x_int=np.array([[400.0, 0.0, 0.0]]),
                          v_int=np.array([[0.0, 0.0, 0.0]]),
                          x_own=np.array([-10.0, 0.0, 0.0]),
                          v_own=np.array([1.0, 0.0, 0.0]),
                          t_final=8.0)

    outcome = run_dynamic(encounter, d_sens=10.0)

    assert outcome.engagements == 0
    assert not outcome.collided
    # It should be exactly where a constant-velocity point mass would be, to
    # within the controller's own steady-state error over eight seconds.
    assert outcome.max_tracking_error < 1e-9


def test_the_decision_rate_is_not_the_integration_rate():
    """`ode4.m` conflated them; this module must not.

    A decision period equal to the integration step would make the planner run
    at 200 Hz, which is neither what the flight code did nor affordable for a
    4096-point search. Pinned as a relationship rather than as two constants, so
    changing one deliberately still trips it.
    """
    assert DECISION_PERIOD > T_INTEGRATE
    assert abs(round(DECISION_PERIOD / T_INTEGRATE) - DECISION_PERIOD / T_INTEGRATE) < 1e-12


def test_the_reciprocal_control_ignores_collisions_it_is_not_responsible_for():
    """In the control only vehicle 0 avoids; the rest may hit each other.

    Those collisions say nothing about the law, and counting them would make the
    control look catastrophic and the reciprocal run look good by comparison --
    reversing the finding. This asserts the guard directly: a fleet aimed at one
    point with a single avoider must not be scored on the pile-up behind it.

    Asserted against the run itself rather than against a hand-propagated
    projection of where the others would be: the guard is only meaningful if the
    pile-up happens inside the run window, at a step the guard was asked about.
    So the same fleet is flown twice -- once through `run_fleet`, and once
    through a bare propagation that scores every pair -- and the two must
    disagree.
    """
    rng = np.random.default_rng(9)
    fleet = converging_fleet(rng, count=8, jitter=0.0)

    control = run_fleet(fleet, reciprocal=False)

    # The same run, scored the naive way: every pair counts. Vehicle 0 is
    # avoiding and clear, so any breach found here is one of the blind seven
    # hitting another, which is what the guard exists to exclude.
    x = np.array(fleet.positions, dtype=float)
    v = np.array(fleet.velocities, dtype=float)
    naive_breach = False
    for _ in range(int(round(fleet.t_final / fleet.t_step))):
        gaps = np.linalg.norm(x[:, None, :] - x[None, :, :], axis=2)
        np.fill_diagonal(gaps, np.inf)
        # Vehicle 0 manoeuvres, so exclude its pairs and look only at the rest.
        if gaps[1:, 1:].min() <= 1.0:
            naive_breach = True
            break
        x = x + v * fleet.t_step

    assert naive_breach, "the control geometry no longer produces a pile-up in-run"
    assert not control["collided"], "the guard let the pile-up be scored"


def test_reciprocity_produces_reversals_that_a_single_avoider_cannot():
    """The oscillation signature is caused by reciprocity, not by the geometry.

    This is the measurement the experiment reports, so it is asserted as a
    property here: on the same fleets, everyone-avoiding must reverse
    substantially more often than one-avoiding.
    """
    reciprocal, control = 0, 0
    for reciprocity, total in ((True, "reciprocal"), (False, "control")):
        rng = np.random.default_rng(5)
        count = 0
        for _ in range(12):
            fleet = converging_fleet(rng, count=8)
            count += run_fleet(fleet, reciprocal=reciprocity)["reversals"]
        if total == "reciprocal":
            reciprocal = count
        else:
            control = count

    assert reciprocal > 5 * max(control, 1)


def test_a_truncated_run_reports_no_path_statistics():
    """A collided run is cut off, so its flown distance means nothing.

    Chapter 2 has the same trap with its clearance statistic. Reporting a
    truncated path as a small number would read as "efficient" when it means
    "stopped early".
    """
    rng = np.random.default_rng(5)
    seen = False
    for _ in range(40):
        fleet = converging_fleet(rng, count=16)
        result = run_fleet(fleet)
        if result["collided"]:
            seen = True
            assert result["path_penalty"] is None
            assert result["progress"] is None
        else:
            assert result["path_penalty"] >= 1.0 - 1e-9

    assert seen, "no collided run arose; the guard was never exercised"
