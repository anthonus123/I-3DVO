"""The Chapter 2 rigid-body ownship, flying against several intruders.

Everything else in `multi/` uses a kinematic ownship that takes its commanded
velocity immediately. That is defensible at the sensing distances the paper is
scoped to -- `results/chapter2/README.md` measures the dynamic and kinematic
columns as identical at `d_sens >= 6 m` -- but it is an assumption, and it is
the paper's largest one. This module removes it.

The ownship here is the thesis's own: the 21-state rigid body of
`sim/dynamics.py` under the Table 2.1 cascade, Spiri mass and inertia, 30 N
thrust saturation, RK4 at 0.005 s. The only thing changed is who tells it where
to go -- `multi.policy.select` against N obstacles instead of the pairwise
Chapter 2 law against one.

Two deliberate choices, both of which change the answer:

**The law is consulted at 20 Hz, not every integration step.** `ode4.m` queries
the law inside the RK4 loop at 0.005 s, which is a 200 Hz planner. The rest of
`multi/` runs at 0.05 s, and a 20 Hz decision loop is what the Chapter 3 flight
code actually flew. Consulting a 4096-point search 200 times a second would also
cost forty times the compute for no modelled benefit.

**The re-plan gate is exposed and defaults to open.** `ode4.m` gates on
`||v - v_target|| < 1e-5`, which the dynamic ownship never re-crosses inside a
run -- so Chapter 2 commands exactly one escape per run. That is commit-once,
which the paper measures as fatal for `N > 1`. Both settings are available here
precisely because the comparison is the point.

The intruder slot of the 21-state vector carries the first intruder and is not
read: the law is fed the real N-intruder set from this module's own bookkeeping.
Leaving it populated rather than zeroed keeps `dynamic_derivative` on the exact
path `sim` exercises, so no new branch of the thesis's dynamics is introduced.
"""

from dataclasses import dataclass

import numpy as np

from sim.dynamics import dynamic_derivative, rebuild_dcm, rotm_to_euler_xyz
from sim.integrator import STATE_DYN
from sim.pid import chapter2_gains

from . import obstacle
from .policy import select

T_INTEGRATE = 0.005         # `ode4.m`'s step, unchanged
DECISION_PERIOD = 0.05      # the rest of `multi/`, and the flown 20 Hz loop
VELOCITY_SATURATION = 3.0   # what `main.m` gave I-3DVO (D15), not Table 2.1's 10


@dataclass
class DynamicRun:
    """What happened to a rigid-body ownship in one multi-intruder encounter."""

    collided: bool
    min_separation: float
    engagements: int
    infeasible_decisions: int
    max_turn: float
    max_tracking_error: float   # largest ||v - v_target|| [m/s], the transient
    settled_fraction: float     # share of decisions taken while within 0.1 m/s


def run_dynamic(encounter, rpz=1.0, d_sens=10.0, margin=0.5, replan=True,
                velocity_saturation=VELOCITY_SATURATION, speed_gains=(1.0,),
                decision_period=DECISION_PERIOD):
    """Fly `encounter` with the thesis's rigid-body ownship and the N-intruder law.

    `encounter` is a `multi.scenario.Encounter` (or anything with the same
    fields), whose `t_step` is ignored: integration is at `T_INTEGRATE` and
    decisions at `decision_period`, which are different things and were conflated
    in `ode4.m`.
    """
    x_int = np.array(encounter.x_int, dtype=float)
    v_int = np.array(encounter.v_int, dtype=float)

    y = np.zeros(STATE_DYN)
    y[0:3] = np.asarray(encounter.x_own, dtype=float)
    y[3:6] = np.asarray(encounter.v_own, dtype=float)
    y[6:12] = np.reshape(np.identity(3)[:, 0:2], 6, order="F")
    y[15:18] = x_int[0]
    y[18:21] = v_int[0]

    controller = chapter2_gains(T_INTEGRATE, velocity_saturation)
    v_target = np.array(encounter.v_own, dtype=float)

    steps = int(round(encounter.t_final / T_INTEGRATE))
    every = max(1, int(round(decision_period / T_INTEGRATE)))

    min_separation = float(np.min(np.linalg.norm(x_int - y[0:3], axis=1)))
    engagements, infeasible, decisions, settled = 0, 0, 0, 0
    max_turn, max_error = 0.0, 0.0
    committed = False

    for step in range(1, steps + 1):
        s1 = dynamic_derivative(y, controller)
        s2 = dynamic_derivative(y + T_INTEGRATE * s1 / 2, controller)
        s3 = dynamic_derivative(y + T_INTEGRATE * s2 / 2, controller)
        s4 = dynamic_derivative(y + T_INTEGRATE * s3, controller)
        y = y + T_INTEGRATE * (s1 + 2 * s2 + 2 * s3 + s4) / 6
        x_int = x_int + v_int * T_INTEGRATE

        x_own, v_own = y[0:3], y[3:6]
        separations = np.linalg.norm(x_int - x_own, axis=1)
        min_separation = min(min_separation, float(separations.min()))
        error = float(np.linalg.norm(v_own - v_target))
        max_error = max(max_error, error)

        if separations.min() < rpz:
            return DynamicRun(True, min_separation, engagements, infeasible,
                              max_turn, max_error,
                              settled / decisions if decisions else 1.0)

        if step % every == 0 and (replan or not committed):
            decisions += 1
            settled += error < 0.1
            obstacles = obstacle.build(x_own, v_own, zip(x_int, v_int),
                                       rpz, d_sens, margin=margin)
            # The law is given the velocity the vehicle is *actually* flying,
            # not the one it was last told to fly. Planning against the target
            # would hide the transient, which is the whole question here.
            choice = select(v_own, obstacles, speed_gains=speed_gains)
            if choice.engaged:
                if not choice.feasible:
                    infeasible += 1
                else:
                    engagements += 1
                    max_turn = max(max_turn, choice.turn)
                    v_target = choice.velocity
                    committed = True

        euler = rotm_to_euler_xyz(rebuild_dcm(y[6:12]))
        controller.update(v_target, y[3:6], euler)

    return DynamicRun(False, min_separation, engagements, infeasible,
                      max_turn, max_error,
                      settled / decisions if decisions else 1.0)
