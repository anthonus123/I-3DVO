"""Neutral mission traffic: aircraft on their own errands that happen to conflict.

The module already has two intruder constructions and neither is what an
airspace looks like:

| construction | the intruder is aimed at |
|---|---|
| `scenario.sample_encounter` | a fixed collision point |
| `stream.sample_stream` | the ownship's **live** velocity when it spawns |
| `mission` (here) | its own second waypoint, and nothing else |

`scenario` flatters the result -- one small turn moves the ownship off the one
point every intruder is aimed at, so the difficulty is flat in N.  `stream` is
the hard case but it is arguably unfair: each intruder re-aims at whatever
velocity the last evasion produced, which no real aircraft does.  This module is
the third thing, and the one that matches "other traffic going about its
business": an intruder is a **start waypoint, an end waypoint and a cruise
speed**, its velocity is `speed * unit(end - start)`, and the ownship's state
appears nowhere in that expression at any time.

## Scenario design is not reaction, and the distinction is the whole point

The waypoints are *placed* so that conflicts are likely: each conflicting leg is
built to pass within a fraction of a metre of a chosen point on the ownship's
**nominal straight path** at a chosen time.  That is scenario design -- the same
thing an air-traffic study does when it seeds a conflict -- and it happens once,
before anything is flown.

It is still neutral in the sense the criterion requires, because:

* the intruder never re-aims.  Once the two waypoints are fixed, its velocity is
  a constant that no later ownship state can change;
* the conflict is therefore *counterfactual*.  If the ownship manoeuvres, the
  intruder flies straight past where the ownship would have been.  In `stream`
  the intruder would follow it.

`tests/test_mission.py` asserts the structural half of that (rule 3): perturb the
ownship and every intruder position and velocity is bit-identical.

## What the frame is

The inertial NED frame of Chapter 2, as everywhere else in `multi`: `x` is the
ownship's nominal track, `y` is lateral, and **`z` is down**.  `_direction`
therefore maps a positive elevation to a negative `z` component, and a
*descending* intruder has a positive `z` velocity.  Getting this backwards would
silently invert `descending_merge` and `restrict_upward` together.

## What is measured, and why the unavoided leg is a closed form

`simulate.run` stops at the first protected-zone breach.  Rule 1 of
`results/multi/SCENARIO_CRITERION.md` needs the separation to **at least two
distinct intruders** to fall below `r_pz` with the law off, and a run that stops
at the first breach structurally cannot see the second.  So the unavoided leg is
propagated in closed form on the same `k * t_step` grid, by
`unavoided_separations`, and `tests/test_mission.py` pins it against
`run(..., avoid=False)` over the prefix the run does produce.

## Rule 1 is satisfied by construction; rules 2 and 4 are the filters

Every conflicting leg is aimed within `MISS_MAX = 0.6 m` of the nominal path and
`r_pz = 1 m`, and every family places at least two of them, so rule 1 passes for
every seed by construction.  It is reported because the criterion asks for it,
not because it discriminates.  The rules that decide whether a seed qualifies
are rule 2 (the law clears every intruder) and rule 4 (more than one decision).
"""

from dataclasses import dataclass, field, replace

import numpy as np

from .scenario import Encounter
from .simulate import run

# The run window and the ownship's own mission.  The ownship flies exactly the
# 30 m from start to goal in `T_FINAL` at `OWN_SPEED`, so every leg in the
# scenario -- the ownship's included -- spans precisely the simulated window and
# no waypoint is reached early or left unreached.
OWN_START = (-15.0, 0.0, 0.0)
OWN_GOAL = (15.0, 0.0, 0.0)
OWN_SPEED = 1.0
T_FINAL = 30.0
T_STEP = 0.05

RPZ = 1.0
D_SENS = 10.0
MARGIN = 0.5

# How near the nominal path a conflicting leg is aimed.  Below `RPZ`, so the
# unavoided encounter is a breach rather than a near miss.
MISS_MAX = 0.6

# Two engagements separated by less than this are one decision.  Fixed before
# the sweep (2026-08-01): without it a single cycle in which `binding` dips to
# zero mid-conflict splits one manoeuvre into two and passes rule 4 spuriously.
# The report carries the episode count at both this gap and zero gap, so a
# scenario that is marginal on the choice is visible rather than absorbed.
EPISODE_GAP = 1.0

FAMILIES = ("head_on", "crossing", "overtaking", "descending_merge",
            "corridor", "converging_swarm")


# -- the scenario -----------------------------------------------------------

@dataclass
class Leg:
    """One aircraft's mission: fly from `start` to `end` at `speed`.

    Plain (not frozen) to match `Encounter`: a frozen dataclass over ndarray
    fields generates an `__eq__` that raises rather than compares.
    """

    start: np.ndarray
    end: np.ndarray
    speed: float

    def velocity(self):
        """The cruise velocity, from the two waypoints and the speed alone.

        This signature is rule 3.  There is no ownship argument and there is
        nowhere for one to enter, which is what makes neutrality structural
        rather than a property of how the function happens to be called.

        A zero-length leg is a stationary aircraft, which is the honest reading
        of "start where you end"; the samplers never produce one.
        """
        direction = np.asarray(self.end, dtype=float) - np.asarray(self.start, dtype=float)
        distance = float(np.linalg.norm(direction))
        if distance == 0.0:
            return np.zeros(3)

        return self.speed * direction / distance


@dataclass
class MissionScenario:
    """A named encounter between one ownship mission and several neutral ones."""

    name: str
    x_own_start: np.ndarray = field(default_factory=lambda: np.array(OWN_START))
    x_own_goal: np.ndarray = field(default_factory=lambda: np.array(OWN_GOAL))
    own_speed: float = OWN_SPEED
    legs: list = field(default_factory=list)
    t_final: float = T_FINAL
    t_step: float = T_STEP
    seed: int = None

    @property
    def count(self):
        return len(self.legs)

    def own_velocity(self):
        """Initial velocity: `own_speed` along the line to the goal."""
        direction = np.asarray(self.x_own_goal, dtype=float) - np.asarray(self.x_own_start, dtype=float)
        distance = float(np.linalg.norm(direction))
        if distance == 0.0:
            return np.zeros(3)

        return self.own_speed * direction / distance

    def nominal(self, t):
        """Where the ownship would be at `t` if it never manoeuvred.

        Used only at *sampling* time, to place waypoints.  Nothing flown reads
        it -- see the module docstring on why that distinction is the point.
        """
        return np.asarray(self.x_own_start, dtype=float) + self.own_velocity() * float(t)


def to_encounter(scenario):
    """The `Encounter` that `simulate.run` accepts.

    A mission leg is a constant velocity over the window by definition, which is
    exactly what `Encounter` propagates, so the conversion is lossless rather
    than an approximation of the mission by a straight line.
    """
    positions = np.array([np.asarray(leg.start, dtype=float) for leg in scenario.legs])
    velocities = np.array([leg.velocity() for leg in scenario.legs])

    return Encounter(x_int=positions.reshape(-1, 3), v_int=velocities.reshape(-1, 3),
                     x_own=np.asarray(scenario.x_own_start, dtype=float),
                     v_own=scenario.own_velocity(),
                     t_final=scenario.t_final, t_step=scenario.t_step)


# -- sampling ---------------------------------------------------------------

def _direction(bearing, elevation):
    """Unit vector from a bearing off `+x` and an elevation above the horizontal.

    `z` is down (NED), hence the minus: a positive elevation climbs.
    """
    return np.array([np.cos(elevation) * np.cos(bearing),
                     np.cos(elevation) * np.sin(bearing),
                     -np.sin(elevation)])


def _random_unit(rng):
    sample = rng.normal(size=3)
    norm = float(np.linalg.norm(sample))
    if norm == 0.0:
        return np.array([1.0, 0.0, 0.0])

    return sample / norm


def _leg_through(point, direction, speed, t_conflict, t_final):
    """Waypoints for a leg that is at `point` at `t_conflict` and flies the window.

    The start waypoint is placed `speed * t_conflict` back along the track, so
    the aircraft departs at `t = 0` and arrives at its end waypoint at
    `t_final`.  Nothing about the ownship survives into the `Leg`: only two
    points and a speed.
    """
    unit = direction / float(np.linalg.norm(direction))

    return Leg(start=point - unit * speed * t_conflict,
               end=point + unit * speed * (t_final - t_conflict),
               speed=float(speed))


def _conflicting(rng, scenario, t_conflict, bearing, elevation, speed,
                 miss_max=MISS_MAX):
    """A leg aimed within `miss_max` of the nominal path at `t_conflict`.

    The one place the ownship enters, and it enters as *scenario design*: the
    aim point is chosen once, before anything flies, and the leg never changes
    afterwards.
    """
    point = scenario.nominal(t_conflict) + _random_unit(rng) * rng.uniform(0.0, miss_max)

    return _leg_through(point, _direction(bearing, elevation), speed,
                        t_conflict, scenario.t_final)


def _family_head_on(rng, scenario):
    """Reciprocal traffic at a similar altitude, plus one or two crossers.

    The reciprocal leg is the hard pairwise case -- the collision cone is
    symmetric about the heading, so there is no cheap side to escape to -- and
    the crossers then take one of the two sides away.
    """
    t_head = rng.uniform(9.0, 15.0)
    legs = [_conflicting(rng, scenario, t_head,
                         bearing=np.pi + np.radians(rng.uniform(-8.0, 8.0)),
                         elevation=np.radians(rng.uniform(-2.0, 2.0)),
                         speed=rng.uniform(1.0, 2.0))]

    for _ in range(int(rng.integers(1, 3))):
        side = 1.0 if rng.random() < 0.5 else -1.0
        legs.append(_conflicting(rng, scenario, rng.uniform(t_head + 3.0, 22.0),
                                 bearing=side * np.radians(rng.uniform(55.0, 125.0)),
                                 elevation=np.radians(rng.uniform(-5.0, 5.0)),
                                 speed=rng.uniform(0.8, 1.8)))

    return legs


def _family_crossing(rng, scenario):
    """Two to four intruders crossing the track at various bearings and altitudes.

    The small elevations are what give "various altitudes": each leg is level to
    within a few degrees but climbs or descends gently across the window, so the
    aircraft start metres apart in `z` and meet the ownship at its own level.
    """
    legs = []
    for _ in range(int(rng.integers(2, 5))):
        side = 1.0 if rng.random() < 0.5 else -1.0
        legs.append(_conflicting(rng, scenario, rng.uniform(9.0, 22.0),
                                 bearing=side * np.radians(rng.uniform(40.0, 140.0)),
                                 elevation=np.radians(rng.uniform(-4.0, 4.0)),
                                 speed=rng.uniform(0.8, 2.0)))

    return legs


def _family_overtaking(rng, scenario):
    """A faster aircraft closing from behind while others cross ahead.

    The overtaker is the case the thesis's law is worst at: the closing speed is
    the *difference* of the two speeds, so the conflict develops slowly and the
    cone is narrow until it is very close.  The crossers are placed earlier so
    the ownship is already displaced when the overtake matures.
    """
    t_over = rng.uniform(12.0, 20.0)
    legs = [_conflicting(rng, scenario, t_over,
                         bearing=np.radians(rng.uniform(-6.0, 6.0)),
                         elevation=np.radians(rng.uniform(-2.0, 2.0)),
                         speed=rng.uniform(1.8, 3.0))]

    for _ in range(int(rng.integers(1, 3))):
        side = 1.0 if rng.random() < 0.5 else -1.0
        legs.append(_conflicting(rng, scenario, rng.uniform(8.0, t_over - 2.0),
                                 bearing=side * np.radians(rng.uniform(50.0, 130.0)),
                                 elevation=np.radians(rng.uniform(-5.0, 5.0)),
                                 speed=rng.uniform(0.8, 1.8)))

    return legs


def _family_descending_merge(rng, scenario):
    """Traffic climbing or descending steeply through the ownship's level.

    Steep elevations are the case the thesis never flew: the 2021 campaign was
    level cruise with a small offset (see `CLAUDE.md` on D12), and an intruder
    with a large vertical velocity removes the vertical escape the flown code's
    upward-only rule (D2) depends on.
    """
    legs = []
    for _ in range(int(rng.integers(2, 5))):
        sign = 1.0 if rng.random() < 0.5 else -1.0
        legs.append(_conflicting(rng, scenario, rng.uniform(9.0, 22.0),
                                 bearing=rng.uniform(0.0, 2.0 * np.pi),
                                 elevation=sign * np.radians(rng.uniform(12.0, 30.0)),
                                 speed=rng.uniform(1.0, 2.2)))

    return legs


# The urban canyon: a lateral half-width and a vertical half-height that every
# corridor leg stays inside for its whole length.
CORRIDOR_WIDTH = 2.5
CORRIDOR_HEIGHT = 2.0


def _family_corridor(rng, scenario):
    """Traffic confined to a narrow tube the ownship must fly along.

    There are no walls in this model -- `simulate.run` has no static geometry --
    so the canyon is realised by **occupancy** rather than by obstacle: every
    intruder's whole leg is constrained to stay within `CORRIDOR_WIDTH` of the
    track laterally and `CORRIDOR_HEIGHT` vertically, so the traffic itself
    covers the directions a lateral escape would use.  That is a weaker
    statement than a real canyon, and it is the honest one: an escape that flies
    through a wall is still counted as clear here.

    The bearing jitter is not drawn and then checked, it is *derived*: the
    largest angle off the corridor axis whose leg still fits inside the tube.
    Widening the jitter without widening the tube would silently stop the family
    being a corridor at all.
    """
    legs = []
    for _ in range(int(rng.integers(3, 6))):
        t_conflict = rng.uniform(9.0, 22.0)
        reciprocal = rng.random() < 0.5
        speed = rng.uniform(1.0, 2.0) if reciprocal else rng.uniform(1.6, 2.6)

        point = scenario.nominal(t_conflict) + _random_unit(rng) * rng.uniform(0.0, MISS_MAX)
        reach = speed * max(t_conflict, scenario.t_final - t_conflict)

        lateral = np.arcsin(np.clip((CORRIDOR_WIDTH - abs(point[1])) / reach, 0.0, 1.0))
        vertical = np.arcsin(np.clip((CORRIDOR_HEIGHT - abs(point[2])) / reach, 0.0, 1.0))

        axis = np.pi if reciprocal else 0.0
        legs.append(_leg_through(point,
                                 _direction(axis + rng.uniform(-lateral, lateral),
                                            rng.uniform(-vertical, vertical)),
                                 speed, t_conflict, scenario.t_final))

    return legs


def _family_converging_swarm(rng, scenario):
    """Five to eight missions that happen to funnel through one volume at once.

    The arrival window is deliberately tight.  This is the family most likely to
    have no feasible escape at all, and it is included for that reason: the
    criterion is a rule fixed in advance and a family that fails it is a null
    result, not a family to be widened until it passes.
    """
    centre = rng.uniform(12.0, 18.0)
    legs = []
    for _ in range(int(rng.integers(5, 9))):
        legs.append(_conflicting(rng, scenario, centre + rng.uniform(-2.5, 2.5),
                                 bearing=rng.uniform(0.0, 2.0 * np.pi),
                                 elevation=np.radians(rng.uniform(-20.0, 20.0)),
                                 speed=rng.uniform(0.9, 2.2)))

    return legs


_SAMPLERS = {
    "head_on": _family_head_on,
    "crossing": _family_crossing,
    "overtaking": _family_overtaking,
    "descending_merge": _family_descending_merge,
    "corridor": _family_corridor,
    "converging_swarm": _family_converging_swarm,
}


def sample_mission(rng, family, seed=None):
    """One randomised scenario from the named family.

    Each family is an *envelope* -- bearings, elevations, speeds, arrival times
    and counts are all drawn -- rather than a hand-placed encounter, so a
    qualifying seed is a member of a population and not a construction.
    """
    sampler = _SAMPLERS.get(family)
    if sampler is None:
        raise ValueError(f"unknown family {family!r}; choose from {', '.join(FAMILIES)}")

    scenario = MissionScenario(name=family, seed=seed)
    scenario.legs = sampler(rng, scenario)

    return scenario


# -- measurement ------------------------------------------------------------

def unavoided_separations(encounter):
    """`(S, N)` separations with the law off, in closed form on the run's grid.

    Both the ownship and every intruder hold a constant velocity, so this *is*
    the `avoid=False` trajectory rather than a model of it -- and unlike
    `run(avoid=False)` it does not stop at the first breach, which is what rule 1
    needs.  `tests/test_mission.py` pins the two against each other.
    """
    steps = int(round(encounter.t_final / encounter.t_step))
    times = np.arange(steps) * encounter.t_step

    x_own = np.asarray(encounter.x_own, dtype=float) + np.outer(times, encounter.v_own)
    x_int = (np.asarray(encounter.x_int, dtype=float)[None, :, :]
             + times[:, None, None] * np.asarray(encounter.v_int, dtype=float)[None, :, :])

    return times, np.linalg.norm(x_int - x_own[:, None, :], axis=2)


def _episodes(engaged, gap_steps):
    """Blocks of engagement separated by at least `gap_steps` clear cycles.

    With continuous re-planning the law turns on *every* cycle while an obstacle
    binds, so `Outcome.engagements` counts cycles and not decisions.  Rule 4
    asks for two or more distinct *times*, which is this.
    """
    count, clear = 0, gap_steps + 1
    for flag in engaged:
        if flag:
            if clear > gap_steps:
                count += 1
            clear = 0
        else:
            clear += 1

    return count


@dataclass
class IntruderOutcome:
    """One neutral aircraft's closest approach, with and without the law."""

    index: int
    unavoided_min: float
    unavoided_time: float
    flown_min: float
    flown_time: float


@dataclass
class ScenarioOutcome:
    """Everything `SCENARIO_CRITERION.md` asks to be reported for one scenario."""

    name: str
    seed: int
    intruders: list

    unavoided_breaches: int         # rule 1: distinct intruders below rpz, law off
    flown_breaches: int             # rule 2: distinct intruders below rpz, law on
    flown_collided: bool
    engagement_episodes: int        # rule 4, debounced by EPISODE_GAP
    engagement_episodes_raw: int    # the same count with no debounce
    engagements: int                # cycles, not decisions
    max_binding: int
    max_turn_deg: float
    infeasible_steps: int

    rule1: bool
    rule2: bool
    rule3: bool
    rule4: bool

    commit_once_collided: bool
    commit_once_min_separation: float
    commit_once_infeasible_steps: int

    @property
    def qualifies(self):
        return self.rule1 and self.rule2 and self.rule3 and self.rule4


def evaluate(scenario, rpz=RPZ, d_sens=D_SENS, margin=MARGIN):
    """Fly one scenario three ways and check it against the fixed criterion.

    The three ways are the counterfactual (closed form, law off), the method
    (`replan=True`) and commit-once (`replan=False`).  Commit-once takes no part
    in whether the scenario qualifies -- it is the measurement the criterion
    document names in advance as the one that could embarrass the paper, so it
    is reported alongside and not folded into the pass/fail.
    """
    encounter = to_encounter(scenario)

    times, unavoided = unavoided_separations(encounter)
    unavoided_min = unavoided.min(axis=0)
    unavoided_at = times[unavoided.argmin(axis=0)]

    flown = run(encounter, rpz=rpz, d_sens=d_sens, margin=margin,
                replan=True, trace=True)
    trace = flown.trace
    flown_sep = trace.separations()
    flown_times = np.array(trace.times)
    flown_min = np.nanmin(flown_sep, axis=0)
    flown_at = flown_times[np.nanargmin(flown_sep, axis=0)]

    committed = run(encounter, rpz=rpz, d_sens=d_sens, margin=margin, replan=False)

    # Rule 3, mechanically: every velocity the encounter flies is the one the
    # waypoints give, and it never changes over the run.
    from_waypoints = all(np.array_equal(leg.velocity(), encounter.v_int[index])
                         for index, leg in enumerate(scenario.legs))
    constant = all(np.array_equal(step, trace.velocities[0]) for step in trace.velocities)

    engaged = [count > 0 for count in trace.binding]
    episodes = _episodes(engaged, int(round(EPISODE_GAP / scenario.t_step)))

    intruders = [IntruderOutcome(index=index,
                                 unavoided_min=float(unavoided_min[index]),
                                 unavoided_time=float(unavoided_at[index]),
                                 flown_min=float(flown_min[index]),
                                 flown_time=float(flown_at[index]))
                 for index in range(encounter.count)]

    return ScenarioOutcome(
        name=scenario.name, seed=scenario.seed, intruders=intruders,
        unavoided_breaches=int((unavoided_min <= rpz).sum()),
        flown_breaches=int((flown_min <= rpz).sum()),
        flown_collided=bool(flown.collided),
        engagement_episodes=episodes,
        engagement_episodes_raw=_episodes(engaged, 0),
        engagements=flown.engagements,
        max_binding=flown.max_binding,
        max_turn_deg=float(np.degrees(flown.max_turn)),
        infeasible_steps=flown.infeasible_steps,
        rule1=bool((unavoided_min <= rpz).sum() >= 2),
        rule2=bool(not flown.collided and (flown_min > rpz).all()),
        rule3=bool(from_waypoints and constant),
        rule4=bool(episodes >= 2 or flown.max_binding >= 2),
        commit_once_collided=bool(committed.collided),
        commit_once_min_separation=float(committed.min_separation),
        commit_once_infeasible_steps=committed.infeasible_steps,
    )


def scan_seeds(family, seeds=200, rpz=RPZ, d_sens=D_SENS, margin=MARGIN):
    """Every qualifying seed for `family` in `range(seeds)`, and the exemplar.

    The exemplar is the **lowest** qualifying seed, with no tie-break -- the
    criterion document fixes that so the figure in the paper cannot be chosen by
    eye.  A family with no qualifying seed returns `exemplar=None`, which is a
    null result to be reported and not an envelope to be widened.
    """
    qualifying, outcomes = [], []
    for seed in range(seeds):
        outcome = evaluate(sample_mission(np.random.default_rng(seed), family, seed=seed),
                           rpz=rpz, d_sens=d_sens, margin=margin)
        outcomes.append(outcome)
        if outcome.qualifies:
            qualifying.append(seed)

    return {"family": family, "seeds_scanned": seeds,
            "qualifying": qualifying,
            "exemplar": qualifying[0] if qualifying else None,
            "outcomes": outcomes}


def perturb_ownship(scenario, x_own_start=None, x_own_goal=None, own_speed=None):
    """A copy with a different ownship mission and the *same* intruder legs.

    The neutrality experiment: nothing about the intruders may move.  Kept here
    rather than in the test because it states the claim -- the legs are shared,
    not re-derived -- in the module that makes it.
    """
    return replace(scenario,
                   x_own_start=(scenario.x_own_start if x_own_start is None
                                else np.asarray(x_own_start, dtype=float)),
                   x_own_goal=(scenario.x_own_goal if x_own_goal is None
                               else np.asarray(x_own_goal, dtype=float)),
                   own_speed=scenario.own_speed if own_speed is None else float(own_speed))
