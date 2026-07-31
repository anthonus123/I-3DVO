"""Fly one multi-intruder encounter and report whether the ownship stayed clear.

The ownship is **kinematic**: it takes the commanded velocity immediately. That
is a modelling choice with a measurement behind it rather than a convenience.
`results/chapter2/README.md`, 2026-07-31: with the Chapter 2 rigid-body ownship
and the same law, the dynamic and kinematic columns agree exactly at
`d_sens >= 6 m` and diverge only below it, where the ownship's ~1 s velocity
time constant is comparable to the time from detection to closest approach. At
the **large sensing distances this work is scoped to**, the kinematic ownship
is therefore not an idealisation that flatters the result; it is what the
dynamic one does.

Below about 4 m that stops being true, and the same measurements show the
reachable-set question takes over -- which is why short sensing is out of scope
here and is named as the next piece of work.

`replan` is the whole comparison. `True` re-solves every step; `False` commits
to the first escape velocity, which is what `ode4.m`'s 1e-5 gate does in
practice (the dynamic ownship's velocity error never re-crosses it inside a
15 s run, so each run commands exactly one escape).
"""

from dataclasses import dataclass

import numpy as np

from . import obstacle
from .policy import select


@dataclass
class Outcome:
    """What happened in one encounter."""

    collided: bool
    min_separation: float
    engagements: int
    infeasible_steps: int       # cycles where every sampled direction was blocked
    max_binding: int            # most obstacles simultaneously violated
    max_turn: float
    max_live: int = 0           # most intruders simultaneously inside d_sens


def run(encounter, rpz=1.0, d_sens=10.0, replan=True, buffer_rate=0.0,
        restrict_upward=False, margin=0.5):
    """Propagate the encounter to `t_final` or to the first protected-zone breach."""
    x_own = np.array(encounter.x_own, dtype=float)
    v_own = np.array(encounter.v_own, dtype=float)
    x_int = np.array(encounter.x_int, dtype=float)
    v_int = np.array(encounter.v_int, dtype=float)

    step = encounter.t_step
    steps = int(round(encounter.t_final / step))

    min_separation = float(np.min(np.linalg.norm(x_int - x_own, axis=1)))
    engagements, infeasible, max_binding, max_turn = 0, 0, 0, 0.0
    committed = False

    for _ in range(steps):
        separations = np.linalg.norm(x_int - x_own, axis=1)
        min_separation = min(min_separation, float(separations.min()))
        if separations.min() <= rpz:
            return Outcome(True, min_separation, engagements, infeasible,
                           max_binding, max_turn)

        if replan or not committed:
            obstacles = obstacle.build(x_own, v_own, zip(x_int, v_int),
                                       rpz, d_sens, buffer_rate, step,
                                       margin=margin)
            choice = select(v_own, obstacles, restrict_upward=restrict_upward)
            max_binding = max(max_binding, choice.binding)
            if choice.engaged:
                if not choice.feasible:
                    infeasible += 1
                else:
                    engagements += 1
                    max_turn = max(max_turn, choice.turn)
                    v_own = choice.velocity
                    committed = True

        x_own = x_own + v_own * step
        x_int = x_int + v_int * step

    return Outcome(False, min_separation, engagements, infeasible,
                   max_binding, max_turn)


def run_stream(stream, rpz=1.0, d_sens=10.0, replan=True, buffer_rate=0.0,
               restrict_upward=False, margin=0.5):
    """Fly a `stream` scenario, launching intruders on schedule.

    The difference from `run` is only where the intruders come from: each is
    launched on a collision course with the ownship's state at the moment it
    appears, so evading one does not evade the next. See `stream.py` for why
    the fixed-collision-point construction does not pose the problem at all.
    """
    from .stream import launch

    x_own = np.array(stream.x_own, dtype=float)
    v_own = np.array(stream.v_own, dtype=float)
    step = stream.t_step
    steps = int(round(stream.t_final / step))

    live_x, live_v = [], []
    pending = 0

    min_separation = np.inf
    engagements, infeasible, max_binding, max_turn, max_live = 0, 0, 0, 0.0, 0
    committed = False

    for index in range(steps):
        t = index * step

        while pending < stream.count and stream.spawn_times[pending] <= t:
            launched = launch(stream, pending, x_own, v_own)
            if launched is not None:
                live_x.append(launched[0])
                live_v.append(launched[1])
            pending += 1

        if live_x:
            x_int = np.array(live_x)
            v_int = np.array(live_v)
            separations = np.linalg.norm(x_int - x_own, axis=1)
            min_separation = min(min_separation, float(separations.min()))
            max_live = max(max_live, int((separations <= d_sens).sum()))
            if separations.min() <= rpz:
                return Outcome(True, min_separation, engagements, infeasible,
                               max_binding, max_turn, max_live)

            if replan or not committed:
                obstacles = obstacle.build(x_own, v_own, zip(x_int, v_int),
                                           rpz, d_sens, buffer_rate, step,
                                           margin=margin)
                choice = select(v_own, obstacles, restrict_upward=restrict_upward)
                max_binding = max(max_binding, choice.binding)
                if choice.engaged:
                    if not choice.feasible:
                        infeasible += 1
                    else:
                        engagements += 1
                        max_turn = max(max_turn, choice.turn)
                        v_own = choice.velocity
                        committed = True

            live_x = list(x_int + v_int * step)
            live_v = list(v_int)

        x_own = x_own + v_own * step

    return Outcome(False, float(min_separation) if np.isfinite(min_separation) else np.inf,
                   engagements, infeasible, max_binding, max_turn, max_live)
