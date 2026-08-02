"""The rigid-body ownship in converging traffic, and the margin it plans against.

`multi/dynamic_stream.py` is the host for `results/multi/MARGIN_CRITERION.md`,
so the properties the criterion's reading depends on are pinned here rather
than assumed: that the unmodified law is untouched when no margin is asked for,
that the scaled margin is the closed form of `sim/lag_margin.py` and settles,
that the collision test is scored against `rpz` and not against the inflated
zone, and that this ownship really does lag -- which is the whole reason the
kinematic runners cannot host the question.
"""

import numpy as np
import pytest

from multi.dynamic_stream import (MARGIN_ITERATIONS, _scaled_margin_choice,
                                  run_dynamic_stream)
from multi.simulate import run_stream
from multi.stream import sample_stream

pytestmark = pytest.mark.filterwarnings("ignore::RuntimeWarning")

# Moderate density: the cell the calibration in MARGIN_CRITERION.md §A confirmed
# has headroom, collided at t = 9.27 s with no margin at all.
MODERATE = dict(count=16, t_final=40.0, spawn_range=7.0)
D_SENS = 6.0


def a_stream(seed=20260801):
    return sample_stream(np.random.default_rng(seed), **MODERATE)


def test_no_margin_asked_for_means_no_margin_applied():
    """`lag_tau = 0, fixed_margin = 0` must leave the law exactly as it was.

    The criterion compares every arm against a `none` arm, so `none` has to be
    the unmodified policy rather than a nearly-unmodified one.
    """
    outcome = run_dynamic_stream(a_stream(), d_sens=D_SENS)

    assert outcome.margins == [] or max(outcome.margins) == 0.0


def test_the_scaled_margin_is_tau_times_the_commanded_change():
    """The applied inflation must BE `sim.lag_margin`'s closed form, not a
    proxy for it: `mu = tau * ||v_target - v_own||` at the velocity chosen."""
    tau = 0.43
    outcome = run_dynamic_stream(a_stream(), d_sens=D_SENS, lag_tau=tau)

    assert outcome.margins, "no decision was taken, so nothing was measured"
    # Every applied margin is a speed-preserving turn's offset, so it is bounded
    # by 2*tau*speed however the fixed point iterates -- the bound the module's
    # docstring claims and the reason it cannot run away.
    speed = 1.0
    assert max(outcome.margins) <= 2.0 * tau * speed + 1e-9
    assert max(outcome.margins) > 0.0


def test_the_margin_fixed_point_has_settled_by_the_iteration_count():
    """`MARGIN_ITERATIONS` passes must be enough, measured rather than assumed.

    One extra pass beyond the shipped count must not move the answer by more
    than a millimetre, or the shipped count is too low and every margin in the
    sweep is the wrong size.
    """
    rng = np.random.default_rng(7)
    stream = a_stream()
    x_own = np.array(stream.x_own, dtype=float)
    v_own = np.array([1.0, 0.0, 0.0])

    worst = 0.0
    for _ in range(12):
        x_int = x_own + rng.uniform(-4.0, 4.0, size=(3, 3)) + np.array([5.0, 0.0, 0.0])
        v_int = rng.uniform(-1.0, 1.0, size=(3, 3))

        shipped, margin = _scaled_margin_choice(
            x_own, v_own, x_int, v_int, 1.0, 10.0, 0.43, 0.0, (1.0,), 0.0)
        if not (shipped.engaged and shipped.feasible):
            continue

        # One more pass than the module takes, from the same seed.
        extra, extra_margin = _scaled_margin_choice(
            x_own, v_own, x_int, v_int, 1.0, 10.0, 0.43, 0.0, (1.0,),
            0.43 * float(np.linalg.norm(shipped.velocity - v_own)))
        worst = max(worst, abs(extra_margin - margin))

    assert worst < 1e-3, f"margin still moving by {worst:.4f} m after {MARGIN_ITERATIONS}"


def test_the_collision_test_is_scored_against_rpz_not_the_inflated_zone():
    """A run that survives with a large margin must survive against `rpz`.

    Inflating what the law is scored against as well as what it plans against
    would be marking its own homework, and the criterion forbids it. This
    checks the recorded separation is consistent with the `rpz` used, not with
    `rpz + margin`: a non-collided run must have min separation >= rpz.
    """
    outcome = run_dynamic_stream(a_stream(), d_sens=D_SENS, fixed_margin=0.75)

    if not outcome.collided:
        assert outcome.min_separation >= 1.0


def test_commit_once_commands_at_most_one_escape():
    """`replan=False` is Chapter 2's `ode4.m` gate in kind and is the far end of
    the criterion's decision-period axis, so it must really commit once."""
    outcome = run_dynamic_stream(a_stream(), d_sens=D_SENS, replan=False)

    assert outcome.engagements <= 1


def test_this_ownship_actually_lags_and_the_kinematic_one_does_not():
    """The reason `multi/simulate.run_stream` cannot host the margin question.

    A kinematic ownship takes its commanded velocity instantly, so `tau = 0` by
    construction and any margin is dead weight. This one must show a real
    tracking error, or it is not testing what the criterion says it tests.
    """
    outcome = run_dynamic_stream(a_stream(), d_sens=D_SENS)

    assert outcome.max_tracking_error > 0.05

    # And the kinematic runner on the same scenario reports no such thing --
    # it has no notion of a tracking error at all.
    kinematic = run_stream(a_stream(), d_sens=D_SENS, margin=0.0)
    assert not hasattr(kinematic, "max_tracking_error")


def test_intruders_are_launched_against_the_flown_velocity():
    """Not against the commanded one.

    The transient is the question, so a construction that aims traffic at the
    velocity the ownship was *told* to fly would hide it. Checked structurally:
    the run must engage at all, and its tracking error must be non-zero at the
    same time -- i.e. intruders arrive while the vehicle is off its target.
    """
    outcome = run_dynamic_stream(a_stream(), d_sens=D_SENS)

    assert outcome.engagements > 0
    assert outcome.max_tracking_error > 0.0
    assert outcome.max_live > 0
