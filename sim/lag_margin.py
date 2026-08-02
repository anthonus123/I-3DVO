"""The planning margin a vehicle's own velocity lag forces on it.

A velocity obstacle assumes the ownship *is* flying the escape velocity. It is
not: it is flying toward it. The thesis measures the consequence without naming
it -- a kinematic ownship clears 0/500 at every sensing distance including 2 m,
and the same escape velocities with Table 2.1's cascade collide 245/500 at
`d_sens = 4` m (`results/chapter2/README.md`). The escape directions are right;
arriving at them in time is what fails. `sim/reachability.py` asks whether a
cell is reachable at all; this module is the constructive half of the same
question.

## The whole effect of a first-order lag is one bounded offset

Command `v_t` at `t = 0` from `v_0` and let the closed loop respond as
`v(t) = v_t + (v_0 - v_t) e^{-t/tau}`. Integrating,

    x(t) - x_ideal(t) = (v_0 - v_t) * tau * (1 - e^{-t/tau})

so the flown path is the planned path displaced **backwards along the change**
by at most

    mu = tau * ||v_t - v_0||                                            (*)

approached monotonically and reached within a few `tau`. There is no other
error: to first order a velocity lag does not bend the planned path, it offsets
it. So the reachability constraint a velocity obstacle needs here is not a set
intersection -- it is a **margin with a closed form**, and one that is larger
exactly when the manoeuvre is larger.

## Why this is worth deriving rather than tuning

`mu` is a property of the *vehicle*, and this repo has measured `tau` for two of
them running the same law: **~1 s** for Chapter 2's cascade and **0.30 s** for
PX4 v1.17.0 on an x500 in SITL (`aas/predict.py`, fitted to a flown escape). At
Chapter 2's speeds (*) is a 1.0-1.5 m offset against `rpz = 1 m` -- the whole
protected zone -- and at PX4's it is 0.30-0.60 m. The same law is safe on one
vehicle and unsafe on the other, for a reason that is now a number rather than a
diagnosis.

It also re-reads the thesis's contribution 3. Eq (2.32) averages the minimum
turn with `pi/2`, giving a hard 45-degree floor that §4.3.2 itself calls
over-conservative: a bigger turn buys a bigger achieved miss, which absorbs the
lag. That is (*) paid for by brute force, with the vehicle's time constant
appearing nowhere. A margin that knows the vehicle asks a fast one for less.

## The fixed point, and why it is bounded

The margin depends on the turn and the turn depends on the margin: a larger
`rpz + mu` widens the cone and demands a larger turn. Iterating (*) is a
fixed-point problem, and it is bounded rather than divergent -- a
speed-preserving turn has `||v_t - v_0|| = 2 s sin(turn/2) <= 2 s`, so
`mu <= 2 tau s` however it iterates. `MAX_ITERATIONS` passes are taken and the
last is used; convergence is measured in `tests/test_lag_margin.py`, not assumed.
"""

from dataclasses import replace

import numpy as np

from .velocity_obstacle import METHOD_OPTIMAL, escape_velocity_ch2

# Enough for the margin to settle well below a centimetre at Chapter 2's scales.
MAX_ITERATIONS = 4


def lag_offset(v_own, v_target, tau):
    """Equation (*): how far behind the planned path the vehicle ends up."""
    return float(tau) * float(np.linalg.norm(np.asarray(v_target, dtype=float)
                                             - np.asarray(v_own, dtype=float)))


def escape_velocity_lag_aware(x_own, v_own, x_int, v_int, params,
                              method=METHOD_OPTIMAL, tau=0.0, fixed_margin=0.0,
                              max_iterations=MAX_ITERATIONS):
    """`escape_velocity_ch2`, planned against `rpz + fixed_margin + tau*||dv||`.

    `tau = 0` and `fixed_margin = 0` is the unmodified law and returns its
    `Solution` untouched, so no reproduced table can move unless a caller asks.

    `fixed_margin` exists for the control a reviewer will demand: a constant
    margin of the same average size. If a constant does as well, the derived,
    manoeuvre-scaled form is decoration, and the honest way to find that out is
    to measure it rather than to argue about it.

    **The collision test is not changed.** The law plans against the inflated
    zone and is still scored against `rpz`, the same separation
    `results/chapter2/` uses. Inflating both would be marking its own homework.
    """
    solution = escape_velocity_ch2(x_own, v_own, x_int, v_int, params, method)
    if (tau <= 0.0 and fixed_margin <= 0.0) or not solution.engaged:
        return solution

    separation = float(np.linalg.norm(np.asarray(x_int, dtype=float)
                                      - np.asarray(x_own, dtype=float)))

    for _ in range(max_iterations):
        inflated_rpz = (params.rpz + fixed_margin
                        + lag_offset(v_own, solution.v_target, tau))

        # An intruder already inside the inflated zone has no cone -- the
        # algebra needs `d_oi > rpz`. Keep the last solution that had one, which
        # is the honest answer: the margin is advisory, the protected zone it is
        # added to is not.
        if separation <= inflated_rpz:
            return solution

        candidate = escape_velocity_ch2(x_own, v_own, x_int, v_int,
                                        replace(params, rpz=inflated_rpz),
                                        method)
        if not candidate.engaged:
            return solution

        solution = candidate

    return solution
