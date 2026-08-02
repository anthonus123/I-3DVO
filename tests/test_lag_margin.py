"""The lag margin: its closed form, its fixed point, and its inertness at tau=0.

The claim under test is `sim/lag_margin.py`'s equation (*) -- that the entire
first-order effect of a velocity lag on the flown path is a bounded backward
offset `tau*||dv||`. It is the premise of the whole direction, so it is checked
against a stepped integration rather than against itself.
"""

import numpy as np
import pytest

from i3dvo.velocity_obstacle import Params
from sim.integrator import DYNAMIC, simulate
from sim.lag_margin import (MAX_ITERATIONS, escape_velocity_lag_aware,
                            lag_offset)
from sim.scenario import sample_encounter
from sim.velocity_obstacle import METHOD_OPTIMAL, escape_velocity_ch2

pytestmark = pytest.mark.filterwarnings("ignore::RuntimeWarning")

# One live conflict, taken from the Section 2.4 construction rather than made
# up: it is the state at the FIRST engagement of the first `sample_encounter`
# draw under seed 20260727 at `d_sens = 4` m, so the geometry is one Table 2.2
# actually contains. A hand-written encounter sat 4.07 m out and never engaged.
OWN_POSITION = np.array([-1.825, 0.0, 0.0])
OWN_VELOCITY = np.array([1.0, 0.0, 0.0])
INTRUDER = np.array([1.9079, -1.2297, 0.6977])
INTRUDER_VELOCITY = np.array([-1.0454, 0.6738, -0.3823])


def test_the_closed_form_is_the_whole_first_order_effect():
    """x(t) - x_ideal(t) = (v0 - vt) * tau * (1 - exp(-t/tau)), integrated."""
    tau, step = 0.7, 1e-4
    v_own = np.array([1.0, 0.0, 0.0])
    v_target = np.array([0.4, 0.9, -0.3])

    velocity, flown, ideal = v_own.copy(), np.zeros(3), np.zeros(3)
    worst = 0.0
    for i in range(1, int(6.0 / step) + 1):
        velocity = velocity + (v_target - velocity) * (step / tau)
        flown = flown + velocity * step
        ideal = ideal + v_target * step
        predicted = (v_own - v_target) * tau * (1.0 - np.exp(-i * step / tau))
        worst = max(worst, float(np.linalg.norm((flown - ideal) - predicted)))

    assert worst < 1e-3
    # And the asymptote is the margin the module plans against.
    assert float(np.linalg.norm(flown - ideal)) == pytest.approx(
        lag_offset(v_own, v_target, tau), abs=2e-3)


def test_the_offset_is_bounded_by_twice_tau_times_speed():
    """A speed-preserving turn has ||dv|| = 2 s sin(turn/2) <= 2 s, so the
    fixed point cannot run away however the iteration behaves."""
    speed, tau = 1.0, 1.5
    params = Params(rpz=1.0, d_sens=10.0, buffer_rate=2.0)

    rng = np.random.default_rng(5)
    for _ in range(40):
        scenario = sample_encounter(rng)
        solution = escape_velocity_lag_aware(scenario.x_own, scenario.v_own,
                                             scenario.x_int, scenario.v_int,
                                             params, METHOD_OPTIMAL, tau=tau)
        if not solution.engaged:
            continue
        assert lag_offset(scenario.v_own, solution.v_target, tau) <= 2 * tau * speed + 1e-9


def test_tau_zero_is_the_unmodified_law():
    """Every reproduced table depends on this being exact, not close."""
    params = Params(rpz=1.0, d_sens=4.0, buffer_rate=2.0)

    rng = np.random.default_rng(3)
    for _ in range(30):
        scenario = sample_encounter(rng)
        plain = escape_velocity_ch2(scenario.x_own, scenario.v_own,
                                    scenario.x_int, scenario.v_int,
                                    params, METHOD_OPTIMAL)
        lagged = escape_velocity_lag_aware(scenario.x_own, scenario.v_own,
                                           scenario.x_int, scenario.v_int,
                                           params, METHOD_OPTIMAL, tau=0.0)

        assert lagged.engaged == plain.engaged
        assert np.array_equal(lagged.v_target, plain.v_target)


def test_the_integrator_default_is_untouched():
    rng = np.random.default_rng(9)
    scenario = sample_encounter(rng)
    params = Params(rpz=1.0, d_sens=3.0, buffer_rate=2.0)

    default = simulate(scenario, params, method=METHOD_OPTIMAL, model=DYNAMIC)
    explicit = simulate(scenario, params, method=METHOD_OPTIMAL, model=DYNAMIC,
                        lag_tau=0.0)

    assert default.collided == explicit.collided
    assert default.steps == explicit.steps
    assert default.min_separation == explicit.min_separation


def test_the_fixed_point_settles():
    """Successive iterations must stop moving the margin, or the closed form is
    being applied to a turn that keeps growing under it."""
    params = Params(rpz=1.0, d_sens=4.0, buffer_rate=2.0)
    tau = 1.0

    margins = []
    for iterations in range(1, MAX_ITERATIONS + 1):
        solution = escape_velocity_lag_aware(OWN_POSITION, OWN_VELOCITY, INTRUDER,
                                             INTRUDER_VELOCITY, params,
                                             METHOD_OPTIMAL, tau=tau,
                                             max_iterations=iterations)
        assert solution.engaged
        margins.append(lag_offset(OWN_VELOCITY, solution.v_target, tau))

    assert abs(margins[-1] - margins[-2]) < 0.01


def test_a_lagging_vehicle_is_asked_for_more_than_a_quick_one():
    """The point of the margin: the same geometry, two vehicles, two answers.

    Stated on the MARGIN, not on the turn angle. The turn is not monotone in
    `tau`, and the reason is the next test.
    """
    params = Params(rpz=1.0, d_sens=4.0, buffer_rate=2.0)

    margins = []
    for tau in (0.0, 0.3, 1.0):
        solution = escape_velocity_lag_aware(OWN_POSITION, OWN_VELOCITY, INTRUDER,
                                             INTRUDER_VELOCITY, params,
                                             METHOD_OPTIMAL, tau=tau)
        assert solution.engaged
        margins.append(lag_offset(OWN_VELOCITY, solution.v_target, tau))

    assert margins[0] == 0.0
    assert margins[0] < margins[1] < margins[2]


def test_the_margin_can_carry_an_encounter_into_the_hyperbolic_branch():
    """Measured 2026-08-01, and it is a coupling worth not rediscovering.

    The margin enters the law as `rpz + mu`, so it widens `alpha_vo =
    arcsin((rpz+mu)/d_oi)` -- the same quantity that decides the conic.
    `results/chapter2/SPEED_GAIN.md` measured the branch as a function of
    `rpz/d_oi`; a lag margin is therefore a THIRD route into the short-sensing
    branch, alongside short range and a wide approach bearing. On this encounter
    the section is elliptical for a quick vehicle and hyperbolic for a slow one,
    and the hyperbolic escape is the smaller turn of the two.
    """
    params = Params(rpz=1.0, d_sens=4.0, buffer_rate=2.0)

    conics = {}
    for tau in (0.0, 0.3, 1.0):
        solution = escape_velocity_lag_aware(OWN_POSITION, OWN_VELOCITY, INTRUDER,
                                             INTRUDER_VELOCITY, params,
                                             METHOD_OPTIMAL, tau=tau)
        conics[tau] = solution.conic

    assert conics[0.0] == "ellipse"
    assert conics[1.0] == "hyperbola"


def test_an_intruder_inside_the_inflated_zone_keeps_the_last_real_solution():
    """The margin is advisory; the protected zone it is added to is not."""
    params = Params(rpz=1.0, d_sens=10.0, buffer_rate=2.0)
    # 1.6 m ahead: outside `rpz`, but well inside `rpz + tau*||dv||` at tau = 5.
    close = OWN_POSITION + np.array([1.6, 0.05, 0.02])

    solution = escape_velocity_lag_aware(OWN_POSITION, OWN_VELOCITY, close,
                                         INTRUDER_VELOCITY, params,
                                         METHOD_OPTIMAL, tau=5.0)

    assert solution.engaged
    assert np.all(np.isfinite(solution.v_target))


# -- the validity gate ----------------------------------------------------

def test_the_baseline_arm_is_bit_identical_to_the_published_pipeline():
    """`sim.experiment_lag_margin`'s baseline must BE `monte_carlo.run_cell`.

    Not "agrees within noise": at one seed the two draw the same encounters in
    the same order, so the collision counts must be equal exactly. The sweep's
    whole reading rests on the baseline arm being the published law untouched,
    and the two call paths reach `simulate` through different code -- this is
    what says they still agree. `n = 40` keeps it a test rather than a sweep.
    """
    from sim.experiment_lag_margin import cell_seed, run_cell
    from sim.monte_carlo import COLUMNS, run_cell as published_cell

    d_sens, runs = 4.0, 40
    column = next(c for c in COLUMNS if c[0] == "I-3DVO-Dyn-Own")

    mine = run_cell((d_sens, "baseline", 0.0, 0.0, runs, cell_seed(d_sens), DYNAMIC))
    theirs = published_cell(d_sens, column, runs,
                            Params(rpz=1.0, buffer_rate=2.0), cell_seed(d_sens))

    assert mine["collisions"] == theirs.collisions
    assert mine["gain_runs"] == theirs.gain_runs
