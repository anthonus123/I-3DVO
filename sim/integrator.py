"""The fixed-step RK4 loop, ported from `ode4.m`. RK4, 0.005 s, 15 s total.

`ode4.m` is not a plain integrator -- the law, the collision check and the
controller update all sit inside the step loop, in an order that matters:

    1. RK4 step
    2. collision check at the new state
    3. re-plan **if** the ownship has settled onto its last commanded velocity
    4. break if step 2 found a collision
    5. update the controller (dynamic) or snap the velocity (kinematic)

Step 3's `norm(v - v_target) < 1e-5` gate is tight enough that the dynamic
ownship spends many steps not consulting the law at all while the intruder
closes. That latency is part of what Table 2.2 measures -- see CLAUDE.md, which
calls this the largest single lever in Chapter 2. Reproduced, not loosened.

A run that breaks early is a collision; one that completes `n_steps` is a
success -- the test `find_fails.m` applies.
"""

from dataclasses import dataclass

import numpy as np

from .dynamics import (STATE_DYN, STATE_KIN, dynamic_derivative,
                       kinematic_derivative, rebuild_dcm, rotm_to_euler_xyz)
from .lag_margin import escape_velocity_lag_aware
from .pid import chapter2_gains
from .velocity_obstacle import METHOD_OPTIMAL

KINEMATIC, DYNAMIC = "kinematic", "dynamic"

REPLAN_GATE = 1e-5      # `norm(y(4:6) - v_target) < 1e-5` in ode4.m


@dataclass
class Run:
    """Outcome of one encounter."""

    collided: bool
    steps: int                  # steps completed; < n_steps means it broke early
    min_separation: float
    engagements: int            # times the law commanded a new escape velocity
    degenerate: int             # times the law could not solve (divergence D14)
    max_gain: int               # largest speed-up gain k commanded
    replans: int = 0            # times the settle gate let the law be consulted
    states: np.ndarray = None   # trajectory, only when `trajectory=True`


def _initial_state(scenario, model):
    if model == KINEMATIC:
        y = np.zeros(STATE_KIN)
        y[0:3] = scenario.x_own
        y[3:6] = scenario.v_own
        y[6:9] = scenario.x_int
        y[9:12] = scenario.v_int
        return y

    y = np.zeros(STATE_DYN)
    y[0:3] = scenario.x_own
    y[3:6] = scenario.v_own
    y[6:12] = np.reshape(np.identity(3)[:, 0:2], 6, order="F")
    y[15:18] = scenario.x_int
    y[18:21] = scenario.v_int
    return y


def _split(y, model):
    """Ownship and intruder positions/velocities, whichever model is running."""
    if model == KINEMATIC:
        return y[0:3], y[3:6], y[6:9], y[9:12]
    return y[0:3], y[3:6], y[15:18], y[18:21]


def simulate(scenario, params, method=METHOD_OPTIMAL, model=DYNAMIC,
             velocity_saturation=None, replan_gate=REPLAN_GATE,
             trajectory=False, lag_tau=0.0, plan_margin=0.0):
    """Run one encounter to a collision or to `t_final`.

    `velocity_saturation` defaults to what `main.m` used per method -- 3 m/s for
    I-3DVO, 10 for the baseline (D15). Pass it to hold the controller fixed.
    `replan_gate` is exposed only so its effect can be measured; `np.inf`
    re-plans every step.

    `lag_tau` is the ownship's velocity time constant, and at its default of 0
    the law is `escape_velocity_ch2` unchanged -- every reproduced table depends
    on that. Above 0 the law plans against `rpz + tau*||dv||`; see
    `sim/lag_margin.py` for why that is the whole first-order effect of the lag.
    `plan_margin` is the constant-margin control for the same experiment.
    """
    if velocity_saturation is None:
        velocity_saturation = 3.0 if method == METHOD_OPTIMAL else 10.0

    h = scenario.t_step
    y = _initial_state(scenario, model)
    v_target = np.array(scenario.v_own, dtype=float)

    if model == KINEMATIC:
        derivative = kinematic_derivative
        controller = None
    else:
        derivative = dynamic_derivative
        controller = chapter2_gains(h, velocity_saturation)

    states = [y.copy()] if trajectory else None
    min_separation = float(np.linalg.norm(scenario.x_int - scenario.x_own))
    engagements = 0
    degenerate = 0
    max_gain = 1
    replans = 0

    for step in range(1, scenario.n_steps + 1):
        s1 = derivative(y, controller)
        s2 = derivative(y + h * s1 / 2, controller)
        s3 = derivative(y + h * s2 / 2, controller)
        s4 = derivative(y + h * s3, controller)
        y = y + h * (s1 + 2 * s2 + 2 * s3 + s4) / 6

        if trajectory:
            states.append(y.copy())

        x_own, v_own, x_int, v_int = _split(y, model)
        separation = float(np.linalg.norm(x_int - x_own))
        min_separation = min(min_separation, separation)

        # `ode4.m` breaks only after consulting the law, so it queries the cone
        # from *inside* the protected zone where `sqrt(d_oi^2 - rpz^2)` is not
        # real. That target is discarded anyway, so returning first is
        # behaviour-preserving and avoids an undefined geometry.
        if separation < params.rpz:
            return Run(collided=True, steps=step, min_separation=min_separation,
                       engagements=engagements, degenerate=degenerate,
                       max_gain=max_gain, replans=replans,
                       states=np.array(states) if trajectory else None)

        if np.linalg.norm(v_own - v_target) < replan_gate:
            replans += 1
            solution = escape_velocity_lag_aware(x_own, v_own, x_int, v_int,
                                                 params, method, tau=lag_tau,
                                                 fixed_margin=plan_margin)
            v_target = solution.v_target
            if solution.engaged:
                engagements += 1
                max_gain = max(max_gain, solution.gain)
            if solution.degenerate:
                degenerate += 1

        if model == KINEMATIC:
            y[3:6] = v_target
        else:
            euler = rotm_to_euler_xyz(rebuild_dcm(y[6:12]))
            controller.update(v_target, y[3:6], euler)

    return Run(collided=False, steps=scenario.n_steps,
               min_separation=min_separation, engagements=engagements,
               degenerate=degenerate, max_gain=max_gain, replans=replans,
               states=np.array(states) if trajectory else None)
