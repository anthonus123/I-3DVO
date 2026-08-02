"""The rigid-body ownship in converging traffic, planning against its own lag.

The missing cell in `multi/`, and `results/multi/MARGIN_CRITERION.md` says why
it had to be built. Two runners already exist and neither can host the margin
question:

- `multi/dynamic.py` flies the thesis's 21-state rigid body, but on
  `multi/scenario.py`'s fixed-collision-point construction, which is measured
  **flat in N** (19.5 deg of turn at `N = 1`, 21.0 at `N = 24`) and scores
  0 collisions in 480. No headroom, so it cannot show an improvement.
- `multi/simulate.run_stream` flies converging traffic, which does pose the
  problem, but with a **kinematic** ownship that takes its commanded velocity
  instantly. For it `tau = 0` by construction and a lag margin is dead weight.

This module is the intersection: `dynamic.py`'s vehicle, `stream.py`'s traffic.
Both halves are imported rather than re-derived, so nothing here is a third
copy of anything.

## The margin, and the fixed point it creates

`sim/lag_margin.py` derives the whole first-order effect of a velocity lag as
one bounded backward offset, `mu = tau*||v_target - v_own||`. That is circular
by construction -- inflating the cones by `mu` changes the escape, which changes
`||dv||`, which changes `mu` -- and bounded rather than divergent, because a
speed-preserving turn has `||dv|| = 2 s sin(turn/2) <= 2 s`, so `mu <= 2 tau s`
however it iterates. `_scaled_margin_choice` below takes `MARGIN_ITERATIONS`
passes and uses the last, the same treatment and for the same reason as
`escape_velocity_lag_aware`.

The iteration is seeded from the **previous cycle's** commanded change rather
than from zero. At 20 Hz the geometry moves very little between decisions, so
the first pass already starts near its own fixed point and the remaining passes
are cheap corrections. Seeding from zero would make the first pass a
zero-margin plan every time, which is the plan being tested against.

## What is deliberately not done

The collision test keeps `rpz`. The margin inflates only what the law plans
against, never what it is scored against -- inflating both would be marking its
own homework. `sim/lag_margin.py` makes the same choice for the same reason.
"""

from dataclasses import dataclass

import numpy as np

from sim.dynamics import dynamic_derivative, rebuild_dcm, rotm_to_euler_xyz
from sim.integrator import STATE_DYN
from sim.pid import chapter2_gains

from . import obstacle
from .dynamic import DECISION_PERIOD, T_INTEGRATE, VELOCITY_SATURATION
from .policy import select
from .stream import launch

# Enough for `mu` to settle well below a centimetre at these speeds, given the
# previous cycle's value as a seed. Convergence is measured in
# `tests/test_dynamic_stream.py`, not assumed.
MARGIN_ITERATIONS = 3


@dataclass
class StreamRun:
    """What happened to a rigid-body ownship in one converging-traffic run."""

    collided: bool
    min_separation: float
    engagements: int
    infeasible_decisions: int
    max_turn: float
    turns: list                 # every commanded turn [rad], for the IQR check
    margins: list               # every inflation actually applied [m]
    max_tracking_error: float   # largest ||v - v_target|| [m/s]
    max_live: int               # most intruders inside `d_sens` at once


def _scaled_margin_choice(x_own, v_own, x_int, v_int, rpz, d_sens,
                          lag_tau, fixed_margin, speed_gains, seed_margin):
    """One decision, planning against `rpz + fixed_margin + tau*||dv||`.

    Returns `(choice, margin_applied)`. With `lag_tau = 0` this is one ordinary
    call and `margin_applied` is `fixed_margin`, so the unmodified law costs
    nothing and stays bit-identical to `multi.dynamic`'s decision.
    """
    margin = fixed_margin + seed_margin
    choice = None

    passes = MARGIN_ITERATIONS if lag_tau > 0.0 else 1
    for _ in range(passes):
        obstacles = obstacle.build(x_own, v_own, zip(x_int, v_int), rpz, d_sens,
                                   margin=margin)
        choice = select(v_own, obstacles, speed_gains=speed_gains)
        if lag_tau <= 0.0:
            break

        # The change the vehicle would actually be asked for. An unengaged or
        # infeasible decision commands nothing, so it implies no offset and the
        # margin falls back to the fixed part alone.
        change = (float(np.linalg.norm(choice.velocity - v_own))
                  if choice.engaged and choice.feasible else 0.0)
        margin = fixed_margin + lag_tau * change

    return choice, margin


def run_dynamic_stream(stream, rpz=1.0, d_sens=10.0, replan=True,
                       fixed_margin=0.0, lag_tau=0.0, speed_gains=(1.0,),
                       velocity_saturation=VELOCITY_SATURATION,
                       decision_period=DECISION_PERIOD):
    """Fly a `stream` scenario with the thesis's rigid-body ownship.

    `stream.t_step` is ignored: integration is at `T_INTEGRATE` and decisions at
    `decision_period`, which are different things and were conflated in `ode4.m`.
    Intruders are launched against the velocity the ownship is **actually
    flying** at that instant, not against its commanded target -- the transient
    is the whole question here, so hiding it in the traffic construction would
    beg it.
    """
    x_own = np.array(stream.x_own, dtype=float)
    v_own = np.array(stream.v_own, dtype=float)

    y = np.zeros(STATE_DYN)
    y[0:3] = x_own
    y[3:6] = v_own
    y[6:12] = np.reshape(np.identity(3)[:, 0:2], 6, order="F")

    controller = chapter2_gains(T_INTEGRATE, velocity_saturation)
    v_target = v_own.copy()

    steps = int(round(stream.t_final / T_INTEGRATE))
    every = max(1, int(round(decision_period / T_INTEGRATE)))

    live_x, live_v = [], []
    pending = 0

    min_separation = np.inf
    engagements, infeasible, max_live = 0, 0, 0
    max_turn, max_error, seed_margin = 0.0, 0.0, 0.0
    turns, margins = [], []
    committed = False

    for step_index in range(1, steps + 1):
        t = step_index * T_INTEGRATE

        while pending < stream.count and stream.spawn_times[pending] <= t:
            launched = launch(stream, pending, y[0:3], y[3:6])
            if launched is not None:
                live_x.append(launched[0])
                live_v.append(launched[1])
            pending += 1

        s1 = dynamic_derivative(y, controller)
        s2 = dynamic_derivative(y + T_INTEGRATE * s1 / 2, controller)
        s3 = dynamic_derivative(y + T_INTEGRATE * s2 / 2, controller)
        s4 = dynamic_derivative(y + T_INTEGRATE * s3, controller)
        y = y + T_INTEGRATE * (s1 + 2 * s2 + 2 * s3 + s4) / 6

        x_own, v_own = y[0:3], y[3:6]
        max_error = max(max_error, float(np.linalg.norm(v_own - v_target)))

        if live_x:
            x_int = np.array(live_x) + np.array(live_v) * T_INTEGRATE
            v_int = np.array(live_v)
            live_x = list(x_int)

            separations = np.linalg.norm(x_int - x_own, axis=1)
            min_separation = min(min_separation, float(separations.min()))
            max_live = max(max_live, int((separations <= d_sens).sum()))

            if separations.min() < rpz:
                return StreamRun(True, min_separation, engagements, infeasible,
                                 max_turn, turns, margins, max_error, max_live)

            if step_index % every == 0 and (replan or not committed):
                choice, applied = _scaled_margin_choice(
                    x_own, v_own, x_int, v_int, rpz, d_sens,
                    lag_tau, fixed_margin, speed_gains, seed_margin)

                if choice.engaged:
                    margins.append(applied)
                    if not choice.feasible:
                        infeasible += 1
                        seed_margin = 0.0
                    else:
                        engagements += 1
                        max_turn = max(max_turn, choice.turn)
                        turns.append(choice.turn)
                        v_target = choice.velocity
                        seed_margin = lag_tau * float(
                            np.linalg.norm(choice.velocity - v_own))
                        committed = True

        euler = rotm_to_euler_xyz(rebuild_dcm(y[6:12]))
        controller.update(v_target, y[3:6], euler)

    return StreamRun(False,
                     float(min_separation) if np.isfinite(min_separation) else np.inf,
                     engagements, infeasible, max_turn, turns, margins,
                     max_error, max_live)
