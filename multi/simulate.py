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

`avoid=False` is a third setting and a different kind of thing: the law is not
consulted at all, so the ownship holds its initial velocity for the whole run.
It is the **counterfactual**, not a policy -- it is what turns "the ownship was
on a collision course" from an assertion into a measurement, by flying the
encounter with nothing steering. Note that the run still stops at the first
protected-zone breach, so a caller that needs to count *every* breach (rule 1 of
`results/multi/SCENARIO_CRITERION.md`) must propagate the straight lines itself;
`multi.mission.unavoided_separations` does, and is pinned against this path.
"""

from dataclasses import dataclass, field

import numpy as np

from . import obstacle
from .policy import select


@dataclass
class Trace:
    """Step-by-step record of one encounter, for figures and walkthroughs.

    Recorded by the same loop that produces `Outcome`, so a figure drawn from a
    trace cannot disagree with the measurement it illustrates. Off by default:
    the sweeps in `experiments` run tens of thousands of encounters and have no
    use for the history.

    Intruder `i` keeps its index for the whole run -- the live list is only ever
    appended to -- so `positions[s][i]` is the same vehicle at every step `s`
    where it exists.
    """

    times: list = field(default_factory=list)           # [s]
    own_position: list = field(default_factory=list)    # (3,) per step
    own_velocity: list = field(default_factory=list)    # (3,) per step, the velocity actually flown over it
    positions: list = field(default_factory=list)       # (M_s, 3) live intruders per step
    velocities: list = field(default_factory=list)      # (M_s, 3) per step
    turn: list = field(default_factory=list)            # commanded turn [rad]; 0 if none, NaN if infeasible
    binding: list = field(default_factory=list)         # obstacles violated by the current velocity
    live: list = field(default_factory=list)            # intruders inside d_sens
    spawn_times: list = field(default_factory=list)     # when intruder i was launched [s]
    collided_at: float = None                           # time of the protected-zone breach, or None

    def separations(self):
        """`(S, N)` separation to every intruder, NaN before it is launched."""
        steps = len(self.times)
        total = max((len(p) for p in self.positions), default=0)
        out = np.full((steps, total), np.nan)
        for step, (x_own, x_int) in enumerate(zip(self.own_position, self.positions)):
            if len(x_int):
                out[step, :len(x_int)] = np.linalg.norm(np.asarray(x_int) - x_own, axis=1)

        return out

    def track(self, index):
        """Intruder `index`'s positions and the times it existed."""
        times, points = [], []
        for t, x_int in zip(self.times, self.positions):
            if index < len(x_int):
                times.append(t)
                points.append(x_int[index])

        return np.array(times), np.array(points)

    def _record(self, t, x_own, v_own, x_int, v_int, turn, binding, live):
        self.times.append(float(t))
        self.own_position.append(np.array(x_own, dtype=float))
        self.own_velocity.append(np.array(v_own, dtype=float))
        self.positions.append(np.array(x_int, dtype=float).reshape(-1, 3))
        self.velocities.append(np.array(v_int, dtype=float).reshape(-1, 3))
        self.turn.append(float(turn))
        self.binding.append(int(binding))
        self.live.append(int(live))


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
    trace: Trace = None         # present only when the caller asked for it


def run(encounter, rpz=1.0, d_sens=10.0, replan=True, buffer_rate=0.0,
        restrict_upward=False, margin=0.5, trace=False, avoid=True,
        speed_gains=(1.0,), selector=select):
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
    history = Trace(spawn_times=[0.0] * len(x_int)) if trace else None

    for index in range(steps):
        t = index * step
        separations = np.linalg.norm(x_int - x_own, axis=1)
        min_separation = min(min_separation, float(separations.min()))
        if separations.min() <= rpz:
            if history is not None:
                history.collided_at = t
                history._record(t, x_own, v_own, x_int, v_int, 0.0, 0,
                                int((separations <= d_sens).sum()))
            return Outcome(True, min_separation, engagements, infeasible,
                           max_binding, max_turn, 0, history)

        turn = 0.0
        binding = 0
        if avoid and (replan or not committed):
            obstacles = obstacle.build(x_own, v_own, zip(x_int, v_int),
                                       rpz, d_sens, buffer_rate, step,
                                       margin=margin)
            choice = selector(v_own, obstacles, restrict_upward=restrict_upward,
                              speed_gains=speed_gains)
            max_binding = max(max_binding, choice.binding)
            binding = choice.binding
            if choice.engaged:
                if not choice.feasible:
                    infeasible += 1
                    turn = np.nan
                else:
                    engagements += 1
                    max_turn = max(max_turn, choice.turn)
                    turn = choice.turn
                    v_own = choice.velocity
                    committed = True

        if history is not None:
            history._record(t, x_own, v_own, x_int, v_int, turn, binding,
                            int((separations <= d_sens).sum()))

        x_own = x_own + v_own * step
        x_int = x_int + v_int * step

    return Outcome(False, min_separation, engagements, infeasible,
                   max_binding, max_turn, 0, history)


def run_stream(stream, rpz=1.0, d_sens=10.0, replan=True, buffer_rate=0.0,
               restrict_upward=False, margin=0.5, trace=False, avoid=True,
               speed_gains=(1.0,), selector=select):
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
    history = Trace() if trace else None

    for index in range(steps):
        t = index * step

        while pending < stream.count and stream.spawn_times[pending] <= t:
            launched = launch(stream, pending, x_own, v_own)
            if launched is not None:
                live_x.append(launched[0])
                live_v.append(launched[1])
                if history is not None:
                    history.spawn_times.append(t)
            pending += 1

        turn = 0.0
        binding = 0
        if live_x:
            x_int = np.array(live_x)
            v_int = np.array(live_v)
            separations = np.linalg.norm(x_int - x_own, axis=1)
            min_separation = min(min_separation, float(separations.min()))
            max_live = max(max_live, int((separations <= d_sens).sum()))
            if separations.min() <= rpz:
                if history is not None:
                    history.collided_at = t
                    history._record(t, x_own, v_own, x_int, v_int, 0.0, 0,
                                    int((separations <= d_sens).sum()))
                return Outcome(True, min_separation, engagements, infeasible,
                               max_binding, max_turn, max_live, history)

            if avoid and (replan or not committed):
                obstacles = obstacle.build(x_own, v_own, zip(x_int, v_int),
                                           rpz, d_sens, buffer_rate, step,
                                           margin=margin)
                choice = selector(v_own, obstacles, restrict_upward=restrict_upward,
                              speed_gains=speed_gains)
                max_binding = max(max_binding, choice.binding)
                binding = choice.binding
                if choice.engaged:
                    if not choice.feasible:
                        infeasible += 1
                        turn = np.nan
                    else:
                        engagements += 1
                        max_turn = max(max_turn, choice.turn)
                        turn = choice.turn
                        v_own = choice.velocity
                        committed = True

            if history is not None:
                history._record(t, x_own, v_own, x_int, v_int, turn, binding,
                                int((separations <= d_sens).sum()))

            live_x = list(x_int + v_int * step)
            live_v = list(v_int)
        elif history is not None:
            history._record(t, x_own, v_own, np.zeros((0, 3)), np.zeros((0, 3)),
                            0.0, 0, 0)

        x_own = x_own + v_own * step

    return Outcome(False, float(min_separation) if np.isfinite(min_separation) else np.inf,
                   engagements, infeasible, max_binding, max_turn, max_live, history)
