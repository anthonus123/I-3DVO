"""Every measurement the multi-intruder paper reports, in one runnable place.

    python3 -m multi.experiments --out results/multi

Nothing in the paper is asserted; each number here is produced by this module
and written to JSON beside the figures. The repo's standing rule applies: a
result quoted as the thesis's is the thesis's, and a result quoted as measured
carries the machine and the date.
"""

import argparse
import json
import os
import platform
import sys
import datetime

import numpy as np

from i3dvo import Params, escape_velocity

from .obstacle import blocked_mask, build
from .policy import _LATTICE, select
from .scenario import sample_encounter
from .simulate import run, run_stream
from .stream import sample_stream

SEED = 20260731

# The encounter the paper walks through and every exemplar figure draws. Chosen
# by criterion, not by taste: commit-once breaches the protected zone,
# re-planning clears it, all four intruders are flying before the breach, and
# at the second decision *two* obstacles bind at once -- so it is a genuine
# multi-intruder conflict rather than two pairwise ones in sequence.
WALKTHROUGH_SEED = 331
WALKTHROUGH_COUNT = 4


def experiment_replanning(runs=400, counts=(1, 2, 3, 4, 6, 8), d_sens=10.0):
    """Continuous re-planning against commit-once, over intruder count.

    Commit-once is what `ode4.m`'s 1e-5 gate produces in practice: the dynamic
    ownship's velocity error never re-crosses the threshold inside a run, so
    each run commands exactly one escape velocity (`CLAUDE.md`).
    """
    rows = []
    for count in counts:
        for replan in (True, False):
            rng = np.random.default_rng(SEED)
            outcomes = [run_stream(sample_stream(rng, count=count), d_sens=d_sens,
                                   replan=replan) for _ in range(runs)]
            separations = [o.min_separation for o in outcomes]
            rows.append({
                "count": count, "replan": replan, "runs": runs,
                "collisions": sum(o.collided for o in outcomes),
                "min_separation_p5": round(float(np.percentile(separations, 5)), 3),
                "min_separation_median": round(float(np.median(separations)), 3),
                "engagements_median": float(np.median([o.engagements for o in outcomes])),
                "infeasible_runs": sum(o.infeasible_steps > 0 for o in outcomes),
                "max_binding": max(o.max_binding for o in outcomes),
            })
    return rows


def experiment_density(runs=200, counts=(8, 16, 32, 64), sensing=(10.0, 15.0)):
    """Arrival COUNT over a 60 s window -- which is not simultaneous density.

    `max_live` is recorded for exactly that reason. Launching 64 intruders over
    a minute does not put 64 inside the sensing sphere at once, and reporting
    the schedule size as though it were the density would overstate what the
    method was asked to do. `experiment_feasible_fraction` is the simultaneous
    measurement; this one is the temporal one, and the two must not be read as
    the same axis.
    """
    rows = []
    for count in counts:
        for d_sens in sensing:
            rng = np.random.default_rng(SEED)
            outcomes = [run_stream(sample_stream(rng, count=count, t_final=60.0),
                                   d_sens=d_sens, replan=True) for _ in range(runs)]
            rows.append({
                "count": count, "d_sens": d_sens, "runs": runs,
                "collisions": sum(o.collided for o in outcomes),
                "infeasible_runs": sum(o.infeasible_steps > 0 for o in outcomes),
                "max_binding": max(o.max_binding for o in outcomes),
                "max_turn_deg": round(float(np.degrees(max(o.max_turn for o in outcomes))), 1),
                "max_live": max(o.max_live for o in outcomes),
                "median_live": float(np.median([o.max_live for o in outcomes])),
                "min_separation_p5": round(float(np.percentile(
                    [o.min_separation for o in outcomes], 5)), 3),
            })
    return rows


def experiment_single_intruder(samples=4000, margins=(0.0, 0.5)):
    """The N = 1 case against `i3dvo`, which is the validated reference.

    Two claims are tested: that the multi-intruder policy leaves the collision
    cone as reliably as the thesis law does, and how much less it turns to do
    it. The thesis's extra turn is deliberate -- Eq (2.32) overturns to absorb
    the ownship's transient -- so the margin-zero row is the pure geometric
    comparison and the margin-0.5 row is the like-for-like one.
    """
    np.seterr(all="ignore")
    params = Params(rpz=1.0, d_sens=10.0, buffer_rate=0.0)

    rows = []
    for margin in margins:
        rng = np.random.default_rng(SEED)
        engaged = 0
        clear_multi = clear_thesis = 0
        turns_multi, turns_thesis = [], []

        for _ in range(samples):
            own_position, own_velocity = np.zeros(3), np.array([1.0, 0.0, 0.0])
            separation = rng.uniform(3.0, 9.5)
            direction = rng.normal(size=3)
            direction /= np.linalg.norm(direction)
            if direction[0] < 0.2:            # keep the intruder ahead (D8's domain)
                continue

            intruder_position = separation * direction
            intruder_velocity = own_velocity - rng.uniform(0.8, 2.5) * direction

            solution = escape_velocity(own_position, own_velocity,
                                       intruder_position, intruder_velocity, params)
            if not solution.engaged:
                continue

            engaged += 1
            obstacles = build(own_position, own_velocity,
                              [(intruder_position, intruder_velocity)],
                              params.rpz, params.d_sens, margin=margin)
            # Safety is judged against the true protected zone, not the
            # inflated one used for planning.
            strict = build(own_position, own_velocity,
                           [(intruder_position, intruder_velocity)],
                           params.rpz, params.d_sens, margin=0.0)

            choice = select(own_velocity, obstacles)
            if choice.feasible and not blocked_mask(strict, choice.velocity[None, :])[0]:
                clear_multi += 1
            if not blocked_mask(strict, solution.v_target[None, :])[0]:
                clear_thesis += 1

            turns_multi.append(float(np.degrees(choice.turn)))
            turns_thesis.append(float(abs(np.degrees(solution.turn_angle))))

        rows.append({
            "margin": margin, "engaged": engaged,
            "clear_multi": clear_multi, "clear_thesis": clear_thesis,
            "turn_multi_median_deg": round(float(np.median(turns_multi)), 2),
            "turn_thesis_median_deg": round(float(np.median(turns_thesis)), 2),
            "multi_turns_no_more_often": round(float(np.mean(
                np.array(turns_multi) <= np.array(turns_thesis) + 1e-9)), 4),
        })

    return rows


def experiment_feasible_fraction(samples=400, counts=(1, 2, 4, 8, 16, 32, 64),
                                 sensing=(10.0, 15.0), rpz=1.0, margin=0.5):
    """What fraction of the speed sphere the obstacles actually remove.

    This is the geometric quantity behind the scaling result, and it is why
    large sensing distances are the tractable regime: the cone half angle is
    `arcsin(r_pz / d)`, so obstacles seen from far away are narrow and remove
    little. It is computed by counting lattice points, so it inherits the same
    resolution the policy searches at.
    """
    rng = np.random.default_rng(SEED)
    rows = []

    for d_sens in sensing:
        for count in counts:
            fractions = []
            for _ in range(samples):
                own_velocity = np.array([1.0, 0.0, 0.0])
                intruders = []
                for _ in range(count):
                    direction = rng.normal(size=3)
                    direction /= np.linalg.norm(direction)
                    separation = rng.uniform(rpz + margin + 0.5, d_sens)
                    position = separation * direction
                    intruders.append((position,
                                      own_velocity - rng.uniform(0.8, 2.5) * direction))

                obstacles = build(np.zeros(3), own_velocity, intruders,
                                  rpz, d_sens, margin=margin)
                blocked = blocked_mask(obstacles, _LATTICE)
                fractions.append(1.0 - float(blocked.mean()))

            rows.append({
                "count": count, "d_sens": d_sens,
                "feasible_fraction_mean": round(float(np.mean(fractions)), 4),
                "feasible_fraction_p5": round(float(np.percentile(fractions, 5)), 4),
                "empty_fraction": round(float(np.mean(np.array(fractions) <= 0.0)), 4),
            })

    return rows


def experiment_fixed_point(runs=200, counts=(1, 2, 4, 8, 16, 24), d_sens=10.0):
    """The construction that looks like a multi-intruder benchmark and is not.

    Generalising the thesis's Monte Carlo to N intruders aims every one of them
    at the same *collision point* -- where the ownship will be if it does not
    manoeuvre. One turn moves it off that point and they all miss together, so
    the difficulty does not grow with N. This measures that, because the claim
    is the reason the stream construction exists and it should not rest on an
    assertion. `scenario.sample_encounter` staggers arrivals by default; the
    result below is that even staggered, the required turn is flat in N.
    """
    rows = []
    for count in counts:
        rng = np.random.default_rng(SEED)
        outcomes = [run(sample_encounter(rng, count=count), d_sens=d_sens,
                        replan=True) for _ in range(runs)]
        turns = [np.degrees(o.max_turn) for o in outcomes if o.engagements]
        rows.append({
            "count": count, "runs": runs, "d_sens": d_sens,
            "collisions": sum(o.collided for o in outcomes),
            "infeasible_runs": sum(o.infeasible_steps > 0 for o in outcomes),
            "engagements_median": float(np.median([o.engagements for o in outcomes])),
            "max_turn_deg": round(float(max(turns)), 1) if turns else 0.0,
            "median_turn_deg": round(float(np.median(turns)), 1) if turns else 0.0,
            "min_separation_p5": round(float(np.percentile(
                [o.min_separation for o in outcomes], 5)), 3),
        })

    return rows


def experiment_exemplar_search(seeds=400, count=WALKTHROUGH_COUNT, d_sens=10.0,
                               margin=0.5, rpz=1.0):
    """Which seeds satisfy the exemplar criteria, and why one of them was taken.

    The figure the paper leads with is an argument, so the encounter behind it
    must not be chosen by eye. The criteria are fixed in advance:

      1. commit-once breaches the protected zone,
      2. re-planning clears it,
      3. every intruder is flying before the breach, so the commit-once panel
         shows the whole encounter rather than a truncated one,
      4. at least one decision has two obstacles binding at once -- otherwise it
         is a sequence of pairwise conflicts, not a multi-intruder one.

    Among the survivors the tie-break is the *tightest spawn window*: the
    encounter whose intruders all appear in the shortest interval is the one
    that fits a figure and the one in which the conflicts genuinely overlap.
    """
    qualifying = []
    for seed in range(seeds):
        def fly(replan):
            return run_stream(sample_stream(np.random.default_rng(seed), count=count),
                              rpz=rpz, d_sens=d_sens, replan=replan, margin=margin,
                              trace=True)

        committed = fly(False)
        if not committed.collided:
            continue

        replanned = fly(True)
        spawns = replanned.trace.spawn_times
        if replanned.collided or len(spawns) < count:
            continue
        if committed.trace.collided_at < max(spawns):
            continue
        if replanned.max_binding < 2:
            continue

        qualifying.append({
            "seed": seed,
            "spawn_window": round(float(max(spawns) - min(spawns)), 2),
            "engagements": replanned.engagements,
            "max_binding": replanned.max_binding,
            "breach_time": round(float(committed.trace.collided_at), 2),
            "commit_min_separation": round(float(committed.min_separation), 3),
        })

    chosen = min(qualifying, key=lambda row: row["spawn_window"]) if qualifying else None

    return {
        "seeds_scanned": seeds, "count": count,
        "qualifying": qualifying,
        "chosen": chosen["seed"] if chosen else None,
        "tie_break": "shortest interval between the first and last spawn",
    }


def experiment_walkthrough(seed=WALKTHROUGH_SEED, count=WALKTHROUGH_COUNT,
                           d_sens=10.0, margin=0.5, rpz=1.0):
    """The decision-by-decision log of the one encounter the paper narrates.

    Written out so every number in the walkthrough -- each turn, which
    obstacles bound it, how much of the sphere was left -- is measured by the
    same loop that produces the tables, rather than read off a figure.

    Both policies are flown. Up to the second decision they are the same run:
    commit-once has already made its single turn and re-planning has not yet
    made its second, so the states coincide and the only difference afterwards
    is whether the law is consulted again.
    """
    def fly(replan):
        return run_stream(sample_stream(np.random.default_rng(seed), count=count),
                          rpz=rpz, d_sens=d_sens, replan=replan, margin=margin,
                          trace=True)

    committed, replanned = fly(False), fly(True)
    trace = replanned.trace
    separations = trace.separations()

    decisions = []
    for index, turn in enumerate(trace.turn):
        if not turn > 0.0:
            continue

        # Rebuild the obstacle set the policy saw, from the recorded state, and
        # report how much of the sphere it left. The feasible fraction does not
        # depend on the ownship's own velocity -- only on relative position and
        # intruder velocity -- so it is well defined without it.
        obstacles = build(trace.own_position[index], trace.own_velocity[index],
                          zip(trace.positions[index], trace.velocities[index]),
                          rpz, d_sens, margin=margin)
        before = (trace.own_velocity[index - 1] if index else
                  np.asarray(trace.own_velocity[0], dtype=float))
        speed = float(np.linalg.norm(trace.own_velocity[index]))
        clear = 1.0 - float(blocked_mask(obstacles, speed * _LATTICE).mean())

        decisions.append({
            "t": round(trace.times[index], 2),
            "turn_deg": round(float(np.degrees(turn)), 1),
            "binding": int(trace.binding[index]),
            "live": int(trace.live[index]),
            "nearest_separation": round(float(min(o.separation for o in obstacles)), 2),
            "feasible_fraction": round(clear, 3),
            "velocity_before": [round(float(c), 3) for c in before],
            "velocity_after": [round(float(c), 3) for c in trace.own_velocity[index]],
        })

    return {
        "seed": seed, "count": count, "d_sens": d_sens, "margin": margin,
        "spawn_times": [round(float(t), 2) for t in trace.spawn_times],
        "decisions": decisions,
        "replan": {
            "collided": bool(replanned.collided),
            "engagements": replanned.engagements,
            "min_separation": round(float(replanned.min_separation), 3),
            "min_separation_per_intruder": [round(float(s), 3)
                                            for s in np.nanmin(separations, axis=0)],
            "max_live": replanned.max_live,
        },
        "commit_once": {
            "collided": bool(committed.collided),
            "engagements": committed.engagements,
            "min_separation": round(float(committed.min_separation), 3),
            "breach_time": (round(float(committed.trace.collided_at), 2)
                            if committed.trace.collided_at is not None else None),
            # 1-based, matching the intruder labels in the figures and the text.
            "breach_intruder": int(np.nanargmin(
                committed.trace.separations()[-1])) + 1 if committed.collided else None,
        },
    }


def experiment_missions(seeds=200, families=None):
    """The neutral-mission scenario suite, against `SCENARIO_CRITERION.md`.

    A third construction, and the one that answers "what if the other aircraft
    are simply going about their own business?". Each intruder flies a fixed
    waypoint leg computed without reference to the ownship, so unlike
    `stream.py` nothing re-aims at the evasion.

    The criterion document names one measurement in advance as the one that
    could embarrass the paper: whether commit-once, which fails in 79% of
    converging two-intruder encounters, also fails here. It is reported against
    **both** denominators, because the qualifying subset is conditioned on the
    law turning twice and that condition correlates with temporally separated
    conflicts -- exactly where commit-once does best. The unconditioned rate is
    the honest one.
    """
    from . import mission

    families = mission.FAMILIES if families is None else families
    rows = []

    for family in families:
        scan = mission.scan_seeds(family, seeds=seeds)
        outcomes = scan["outcomes"]
        qualifying = scan["qualifying"]
        binding = [o.max_binding for o in outcomes]
        turns = [o.max_turn_deg for o in outcomes]

        exemplar = None
        if scan["exemplar"] is not None:
            chosen = outcomes[scan["exemplar"]]
            exemplar = {
                "seed": scan["exemplar"],
                "intruders": [
                    {"index": i.index + 1,
                     "unavoided_min": round(i.unavoided_min, 3),
                     "unavoided_time": round(i.unavoided_time, 2),
                     "flown_min": round(i.flown_min, 3),
                     "flown_time": round(i.flown_time, 2)}
                    for i in chosen.intruders],
                "engagement_episodes": chosen.engagement_episodes,
                "max_binding": chosen.max_binding,
                "max_turn_deg": round(chosen.max_turn_deg, 1),
                "commit_once_collided": chosen.commit_once_collided,
                "commit_once_min_separation": round(chosen.commit_once_min_separation, 3),
            }

        rows.append({
            "family": family,
            "seeds_scanned": seeds,
            "qualifying": len(qualifying),
            "exemplar_seed": scan["exemplar"],
            "intruders_median": int(np.median([len(o.intruders) for o in outcomes])),
            "flown_collisions": sum(o.flown_collided for o in outcomes),
            "flown_infeasible_runs": sum(o.infeasible_steps > 0 for o in outcomes),
            "max_binding_counts": {str(k): int(sum(1 for b in binding if b == k))
                                   for k in sorted(set(binding))},
            "turn_median_deg": round(float(np.median(turns)), 1),
            "turn_max_deg": round(float(np.max(turns)), 1),
            "commit_once_breaches_qualifying": sum(
                outcomes[seed].commit_once_collided for seed in qualifying),
            "commit_once_breaches_all": sum(o.commit_once_collided for o in outcomes),
            "commit_once_min_separation_median": round(
                float(np.median([o.commit_once_min_separation for o in outcomes])), 3),
            "exemplar": exemplar,
        })

    return rows


def _static_population(rng, count, d_sens, rpz, margin):
    """One draw of `count` simultaneous intruders, as `feasible_fraction` makes it.

    Factored out so the speed-ladder sweep is measured on the *same* population
    as the published feasible-fraction column rather than on a lookalike. The
    draw is unchanged: uniform direction, separation uniform in
    `[rpz + margin + 0.5, d_sens]`, closing on the ownship.
    """
    own_velocity = np.array([1.0, 0.0, 0.0])
    intruders = []
    for _ in range(count):
        direction = rng.normal(size=3)
        direction /= np.linalg.norm(direction)
        separation = rng.uniform(rpz + margin + 0.5, d_sens)
        intruders.append((separation * direction,
                          own_velocity - rng.uniform(0.8, 2.5) * direction))

    return own_velocity, build(np.zeros(3), own_velocity, intruders,
                               rpz, d_sens, margin=margin)


def experiment_speed_ladder(samples=400, counts=(1, 2, 4, 8, 16, 32),
                            d_sens=10.0, rpz=1.0, margin=0.5,
                            ladder=(1.0, 2.0, 3.0)):
    """The thesis's own contribution 2, generalised to N intruders.

    I-3DVO steps a gain `k` on the ownship's speed until the turn equation has
    a solution (Eq 2.30), because under short sensing pure turning has none.
    The multi-intruder policy inherits the same failure in a different guise:
    when every direction on the speed sphere is blocked it reports an empty
    feasible set. Searching shells of increasing radius is the same idea, and
    the geometry is not a scaling -- each cone's apex sits at its intruder's
    velocity, so a larger shell sits differently against every one of them.

    Measured against the gain-1 column of `feasible_fraction`, on the same draw.
    """
    rng = np.random.default_rng(SEED)
    rows = []

    for count in counts:
        empty_plain, empty_ladder = 0, 0
        gains, turns_plain, turns_gained = [], [], []
        for _ in range(samples):
            own_velocity, obstacles = _static_population(rng, count, d_sens, rpz, margin)

            plain = select(own_velocity, obstacles)
            geared = select(own_velocity, obstacles, speed_gains=ladder)

            if plain.engaged and not plain.feasible:
                empty_plain += 1
            if geared.engaged and not geared.feasible:
                empty_ladder += 1

            if geared.engaged and geared.feasible:
                gains.append(geared.gain)
                if geared.gain == 1.0:
                    turns_plain.append(np.degrees(geared.turn))
                else:
                    turns_gained.append(np.degrees(geared.turn))

        rows.append({
            "count": count, "d_sens": d_sens,
            "empty_fraction_plain": round(empty_plain / samples, 4),
            "empty_fraction_ladder": round(empty_ladder / samples, 4),
            "resolved_at_gain": {str(int(k)): int(sum(1 for g in gains if g == k))
                                 for k in ladder},
            "turn_median_gain1_deg": (round(float(np.median(turns_plain)), 1)
                                      if turns_plain else None),
            "turn_median_gained_deg": (round(float(np.median(turns_gained)), 1)
                                       if turns_gained else None),
        })

    return rows


LADDER_REGIMES = (
    # (label, count, d_sens, spawn_range)
    ("long sensing", 16, 10.0, 12.0),
    ("long sensing", 32, 10.0, 12.0),
    ("long sensing", 64, 10.0, 12.0),
    ("close traffic", 64, 5.0, 6.0),
    ("close traffic", 96, 5.0, 6.0),
    ("close traffic", 96, 3.5, 4.0),
    # Density control, at the same sensing distance and construction as the row
    # above. Without these the table invites the reading that 3.5 m is what
    # breaks the speed-preserving policy, which would contradict
    # `experiment_dynamic_ownship` -- where a rigid-body ownship clears every
    # encounter at 3 m. It is the density, not the range.
    ("density control", 4, 3.5, 4.0),
    ("density control", 16, 3.5, 4.0),
    ("density control", 48, 3.5, 4.0),
)


def experiment_ladder_closed_loop(runs=150, regimes=LADDER_REGIMES,
                                  ladder=(1.0, 2.0, 3.0)):
    """What the speed ladder costs once the encounter is allowed to continue.

    The static sweep above is a single decision. Flying at two or three times
    speed carries the ownship through the traffic faster, which shortens the
    time to closest approach on the next cycle while `arcsin(rpz/d)` widens the
    cones -- so a ladder that unambiguously helps one decision could still hurt
    a run. Nobody has measured that, and it is reported here whichever way it
    comes out.

    Converging traffic (`stream`) rather than mission traffic, because it is
    the population that actually produces infeasible cycles: mission traffic at
    these envelopes has none at all, so the ladder would never fire.
    """
    rows = []

    for label, count, d_sens, spawn_range in regimes:
        for gains in ((1.0,), ladder):
            rng = np.random.default_rng(SEED + count)
            collisions, infeasible_runs, engagements = 0, 0, []
            minima, turns, commanded = [], [], []
            for _ in range(runs):
                scenario = sample_stream(rng, count=count, t_final=60.0,
                                         spawn_range=spawn_range)
                outcome = run_stream(scenario, d_sens=d_sens, replan=True,
                                     speed_gains=gains, trace=True)
                collisions += bool(outcome.collided)
                infeasible_runs += outcome.infeasible_steps > 0
                engagements.append(outcome.engagements)
                turns.append(np.degrees(outcome.max_turn))
                if np.isfinite(outcome.min_separation):
                    minima.append(outcome.min_separation)
                commanded.append(float(np.max(np.linalg.norm(
                    np.array(outcome.trace.own_velocity), axis=1))))

            rows.append({
                "regime": label, "count": count, "d_sens": d_sens,
                "spawn_range": spawn_range,
                "ladder": list(gains), "runs": runs,
                "collisions": collisions,
                "runs_with_infeasible_cycle": int(infeasible_runs),
                "min_separation_p5": round(float(np.percentile(minima, 5)), 3),
                "min_separation_median": round(float(np.median(minima)), 3),
                "engagements_median": int(np.median(engagements)),
                "max_turn_median_deg": round(float(np.median(turns)), 1),
                "max_speed_median": round(float(np.median(commanded)), 3),
                "runs_that_sped_up": int(sum(1 for v in commanded if v > 1.001)),
            })

    return rows


def experiment_plane_family(samples=400, counts=(1, 2, 4, 8, 16, 32),
                            plane_counts=(12, 24, 48), d_sens=10.0,
                            rpz=1.0, margin=0.5):
    """What searching the whole sphere buys over Jenie's twelve planes.

    The literature review for this paper established that the parent 3DVO
    method already handled several intruders, by searching a discrete family of
    twelve avoidance planes and keeping escape points outside every other
    obstacle. Escape directions reachable from `P` planes lie on `P` great
    circles through the heading -- a set of measure zero on the sphere the
    policy here searches. Whether the continuum buys anything is an empirical
    question, and this is the experiment that answers it.

    `planes.select` shares this module's obstacles, feasibility test, objective
    and refinement, so the only difference measured is the search set.
    """
    from . import planes

    rng = np.random.default_rng(SEED)
    rows = []

    for count in counts:
        populations = [_static_population(rng, count, d_sens, rpz, margin)
                       for _ in range(samples)]
        globals_ = [select(v, o) for v, o in populations]

        # I-3DVO's own rule first: one plane, in closed form, for the intruder
        # being resolved. This is the measurement that says what contribution 1
        # costs once there is more than one aircraft.
        missed, both_failed, gap = 0, 0, []
        for (v_own, obstacles), best in zip(populations, globals_):
            single = planes.select_i3dvo(v_own, obstacles)
            if not single.engaged:
                continue
            if not single.feasible:
                if best.feasible:
                    missed += 1
                else:
                    both_failed += 1
            elif best.feasible:
                gap.append(np.degrees(single.turn - best.turn))

        rows.append({
            "count": count, "planes": 1, "rule": "i3dvo optimal plane",
            "engaged": sum(1 for c in globals_ if c.engaged),
            "empty_only_for_planes": missed,
            "empty_for_both": both_failed,
            "extra_turn_median_deg": (round(float(np.median(gap)), 2)
                                      if gap else None),
            "extra_turn_p90_deg": (round(float(np.percentile(gap, 90)), 2)
                                   if gap else None),
            "extra_turn_max_deg": (round(float(np.max(gap)), 2) if gap else None),
        })

        for n_planes in plane_counts:
            missed, both_failed, gap = 0, 0, []
            for (v_own, obstacles), best in zip(populations, globals_):
                restricted = planes.select(v_own, obstacles, n_planes=n_planes)
                if not restricted.engaged:
                    continue
                if not restricted.feasible:
                    if best.feasible:
                        missed += 1
                    else:
                        both_failed += 1
                elif best.feasible:
                    gap.append(np.degrees(restricted.turn - best.turn))

            engaged = sum(1 for c in globals_ if c.engaged)
            rows.append({
                "count": count, "planes": n_planes, "rule": "plane family",
                "engaged": engaged,
                "empty_only_for_planes": missed,
                "empty_for_both": both_failed,
                "extra_turn_median_deg": (round(float(np.median(gap)), 2)
                                          if gap else None),
                "extra_turn_p90_deg": (round(float(np.percentile(gap, 90)), 2)
                                       if gap else None),
                "extra_turn_max_deg": (round(float(np.max(gap)), 2)
                                       if gap else None),
            })

    return rows


def experiment_upward_only(samples=400, counts=(1, 2, 4, 8, 16),
                           d_sens=10.0, rpz=1.0, margin=0.5,
                           ladder=(1.0, 2.0, 3.0)):
    """What the flown law's upward-only escape costs when there are several.

    Divergence D2: every escape the 2021 campaign flew was a climb, so the
    quadrotor never thrusts toward the ground. Section 3.3.4 of the thesis
    blames that restriction for flight-test failure 16a and suggests it may
    explain 23c. The multi-intruder policy turns it off by default, on the
    argument that with several obstacles the upper half of the sphere is often
    covered outright -- and that argument was asserted rather than measured,
    which is what this repairs.

    Reported with the speed ladder as well, because raising the speed is the
    other way out of a covered hemisphere and the two interact.
    """
    rng = np.random.default_rng(SEED)
    rows = []

    for count in counts:
        free, up_only, up_only_geared = 0, 0, 0
        engaged = 0
        extra = []
        for _ in range(samples):
            own_velocity, obstacles = _static_population(rng, count, d_sens, rpz, margin)

            unrestricted = select(own_velocity, obstacles)
            if not unrestricted.engaged:
                continue
            engaged += 1

            restricted = select(own_velocity, obstacles, restrict_upward=True)
            geared = select(own_velocity, obstacles, restrict_upward=True,
                            speed_gains=ladder)

            free += bool(unrestricted.feasible)
            up_only += bool(restricted.feasible)
            up_only_geared += bool(geared.feasible)
            if unrestricted.feasible and restricted.feasible:
                extra.append(np.degrees(restricted.turn - unrestricted.turn))

        rows.append({
            "count": count, "engaged": engaged,
            "feasible_unrestricted": free,
            "feasible_upward_only": up_only,
            "feasible_upward_only_with_ladder": up_only_geared,
            "lost_to_the_restriction": free - up_only,
            "extra_turn_median_deg": (round(float(np.median(extra)), 2)
                                      if extra else None),
            "extra_turn_p90_deg": (round(float(np.percentile(extra, 90)), 2)
                                   if extra else None),
        })

    return rows


def experiment_cost(samples=200, counts=(1, 2, 4, 8, 16, 32), d_sens=10.0,
                    rpz=1.0, margin=0.5):
    """What one decision costs, against the thesis's reported 0.1 ms.

    This matters because of the argument in the paper's plane-comparison
    section. We say the thesis's first contribution traded generality for a
    single closed-form evaluation instead of twelve, and that the trade is
    defensible on the Raspberry Pi 2 companion computer the campaign flew. A
    paper making that argument should say what its own selection costs, or the
    criticism is free.

    Wall clock on one machine, and not comparable with the thesis's figure
    except in order of magnitude: different hardware, and the 0.1 ms was
    measured on an i7-9700K.
    """
    from timeit import default_timer

    from . import planes

    rng = np.random.default_rng(SEED)
    rows = []

    for count in counts:
        populations = [_static_population(rng, count, d_sens, rpz, margin)
                       for _ in range(samples)]

        timings = {}
        for label, call in (("sphere lattice", lambda v, o: select(v, o)),
                            ("12 planes", lambda v, o: planes.select(v, o)),
                            ("i3dvo 1 plane", lambda v, o: planes.select_i3dvo(v, o))):
            start = default_timer()
            for v_own, obstacles in populations:
                call(v_own, obstacles)
            timings[label] = round(1e3 * (default_timer() - start) / samples, 4)

        rows.append({"count": count, "milliseconds_per_decision": timings})

    return rows


def experiment_sensing_noise(runs=200, count=4, d_sens=10.0, rpz=1.0,
                             sigmas=(0.0, 0.25, 0.5, 1.0), margins=(0.5, 1.0, 1.5)):
    """Does the planning margin survive the position error the thesis measured?

    Everything else in this paper assumes exact intruder states. The thesis does
    not have that luxury: it reports PX4 position estimates drifting by up to
    1 m in flight, against a 3 m sensing distance in test 23c. The margin `mu`
    is the only thing standing between a tangent escape and the protected zone,
    and it is 0.5 m by default -- so the obvious question is whether an error of
    the size actually observed eats it.

    The law plans against a *noisy* estimate of each intruder, refreshed every
    cycle, and safety is judged against the truth. Noise is independent per
    cycle, which is the optimistic case: a real estimator's error is correlated
    in time and would not partly average out the way this one does. Read the
    numbers as a lower bound on the damage.
    """
    rows = []

    for sigma in sigmas:
        for margin in margins:
            rng = np.random.default_rng(SEED)
            collisions, minima = 0, []
            for _ in range(runs):
                encounter = sample_encounter(rng, count=count)
                x_own = np.array(encounter.x_own, dtype=float)
                v_own = np.array(encounter.v_own, dtype=float)
                x_int = np.array(encounter.x_int, dtype=float)
                v_int = np.array(encounter.v_int, dtype=float)

                step = encounter.t_step
                closest = np.inf
                collided = False
                for _index in range(int(round(encounter.t_final / step))):
                    separations = np.linalg.norm(x_int - x_own, axis=1)
                    closest = min(closest, float(separations.min()))
                    if separations.min() <= rpz:
                        collided = True
                        break

                    # What the ownship believes it sees this cycle.
                    seen_x = x_int + sigma * rng.normal(size=x_int.shape)
                    seen_v = v_int + sigma * rng.normal(size=v_int.shape)
                    obstacles = build(x_own, v_own, zip(seen_x, seen_v),
                                      rpz, d_sens, margin=margin)
                    choice = select(v_own, obstacles)
                    if choice.engaged and choice.feasible:
                        v_own = choice.velocity

                    x_own = x_own + v_own * step
                    x_int = x_int + v_int * step

                collisions += collided
                minima.append(closest)

            rows.append({
                "sigma": sigma, "margin": margin, "runs": runs,
                "collisions": collisions,
                "min_separation_p5": round(float(np.percentile(minima, 5)), 3),
                "min_separation_median": round(float(np.median(minima)), 3),
            })

    return rows


def experiment_reciprocal(runs=40, counts=(2, 4, 8, 16), d_sens=10.0):
    """What happens when every vehicle runs this law, not just the ownship.

    The whole paper assumes indifferent intruders, which is right for
    uncooperative traffic and wrong for a fleet. A plain velocity obstacle
    applied by both parties is known to oscillate -- it is why RVO exists -- and
    this policy has none of that machinery, so the question is how badly it
    behaves when used reciprocally.

    The control is the same geometry and the same law with only vehicle 0
    avoiding, and safety is judged only on pairs containing an avoiding vehicle:
    in the control the others fly blind into each other at the centre, which
    says nothing about the law.
    """
    from .reciprocal import converging_fleet, run_fleet

    rows = []
    for count in counts:
        for reciprocal in (True, False):
            rng = np.random.default_rng(SEED + count)
            collisions, reversals, infeasible = 0, 0, 0
            minima, penalties = [], []
            for _ in range(runs):
                fleet = converging_fleet(rng, count=count)
                result = run_fleet(fleet, d_sens=d_sens, reciprocal=reciprocal)
                collisions += result["collided"]
                reversals += result["reversals"]
                infeasible += result["infeasible"]
                minima.append(result["min_separation"])
                if result["path_penalty"] is not None:
                    penalties.append(result["path_penalty"])

            rows.append({
                "count": count, "reciprocal": reciprocal, "runs": runs,
                "collisions": collisions,
                "reversals": reversals,
                "infeasible": infeasible,
                "min_separation_p5": round(float(np.percentile(minima, 5)), 3),
                "min_separation_median": round(float(np.median(minima)), 3),
                "path_penalty_mean": (round(float(np.mean(penalties)), 4)
                                      if penalties else None),
            })

    return rows


def experiment_dynamic_ownship(runs=60, count=4, sensing=(10.0, 6.0, 4.0, 3.0)):
    """Do the small turns survive the thesis's own rigid-body ownship?

    Everything else here flies a kinematic ownship, on the measurement that the
    dynamic and kinematic Chapter 2 columns agree at `d_sens >= 6 m`. That
    measurement was made for the *pairwise* law commanding one escape. This one
    commands a new velocity every cycle at 20 Hz, and the turns are smaller, so
    neither the transient argument nor its conclusion carries over for free.

    Both re-plan settings are run at every sensing distance, because the
    interesting failure is the one where re-planning is necessary for the
    geometry and harmful for the controller.
    """
    from .dynamic import run_dynamic

    rows = []
    for d_sens in sensing:
        for replan in (True, False):
            rng = np.random.default_rng(SEED)
            kinematic_collisions, dynamic_collisions = 0, 0
            minima, errors, settled = [], [], []
            for _ in range(runs):
                encounter = sample_encounter(rng, count=count)
                kinematic = run(encounter, d_sens=d_sens, replan=replan)
                flown = run_dynamic(encounter, d_sens=d_sens, replan=replan)

                kinematic_collisions += kinematic.collided
                dynamic_collisions += flown.collided
                minima.append(flown.min_separation)
                errors.append(flown.max_tracking_error)
                settled.append(flown.settled_fraction)

            rows.append({
                "d_sens": d_sens, "replan": replan, "runs": runs,
                "collisions_kinematic": kinematic_collisions,
                "collisions_dynamic": dynamic_collisions,
                "min_separation_p5": round(float(np.percentile(minima, 5)), 3),
                "min_separation_median": round(float(np.median(minima)), 3),
                "max_tracking_error_median": round(float(np.median(errors)), 3),
                "settled_fraction_median": round(float(np.median(settled)), 3),
            })

    return rows


def experiment_plane_family_dynamic(runs=100, counts=(4, 8, 16), d_sens=10.0):
    """The plane comparison inside encounters, not on a static draw.

    The static answer is that the whole sphere buys very little over twelve
    planes and a great deal over one. A dynamic run re-chooses the plane family
    every cycle against evolving geometry, so a search set that is merely
    adequate each cycle may still accumulate a worse trajectory -- or may
    recover, because a later cycle can fix an earlier compromise. Which of those
    happens is not deducible from the static table.

    Flown on the **converging stream**, not on `sample_encounter`. The first
    attempt used the latter and every search set scored identically, which is
    uninformative rather than reassuring: Section "Constructing a scenario"
    measures that construction as flat in N, so it cannot separate methods. The
    stream is the population that poses the problem.
    """
    from . import planes

    rows = []
    selectors = (("sphere lattice", select),
                 ("12 planes", planes.select),
                 ("i3dvo 1 plane", planes.select_i3dvo))

    for count in counts:
        for label, selector in selectors:
            rng = np.random.default_rng(SEED)
            collisions, infeasible_runs = 0, 0
            minima, turns = [], []
            for _ in range(runs):
                scenario = sample_stream(rng, count=count, t_final=60.0)
                outcome = run_stream(scenario, d_sens=d_sens, replan=True,
                                     selector=selector)
                collisions += outcome.collided
                infeasible_runs += outcome.infeasible_steps > 0
                minima.append(outcome.min_separation)
                turns.append(np.degrees(outcome.max_turn))

            rows.append({
                "count": count, "search": label, "runs": runs,
                "collisions": collisions,
                "runs_with_infeasible_cycle": int(infeasible_runs),
                "min_separation_p5": round(float(np.percentile(minima, 5)), 3),
                "max_turn_median_deg": round(float(np.median(turns)), 2),
            })

    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", default="results/multi")
    parser.add_argument("--quick", action="store_true",
                        help="smaller samples, for checking the plumbing")
    parser.add_argument("--only", nargs="+", metavar="NAME",
                        help="re-measure only these experiments and merge them "
                             "into the existing JSON, leaving the rest untouched")
    args = parser.parse_args()

    os.makedirs(args.out, exist_ok=True)
    scale = 0.1 if args.quick else 1.0

    experiments = {
        "replanning": lambda: experiment_replanning(runs=int(400 * scale)),
        "single_intruder": lambda: experiment_single_intruder(samples=int(4000 * scale)),
        "density": lambda: experiment_density(runs=int(200 * scale)),
        "feasible_fraction": lambda: experiment_feasible_fraction(samples=int(400 * scale)),
        "fixed_point": lambda: experiment_fixed_point(runs=int(200 * scale)),
        "missions": lambda: experiment_missions(seeds=int(200 * scale) or 20),
        "speed_ladder": lambda: experiment_speed_ladder(samples=int(400 * scale) or 40),
        "ladder_closed_loop": lambda: experiment_ladder_closed_loop(runs=int(80 * scale) or 15),
        "plane_family": lambda: experiment_plane_family(samples=int(400 * scale) or 40),
        "upward_only": lambda: experiment_upward_only(samples=int(400 * scale) or 40),
        "cost": lambda: experiment_cost(samples=int(200 * scale) or 20),
        "sensing_noise": lambda: experiment_sensing_noise(runs=int(200 * scale) or 20),
        "reciprocal": lambda: experiment_reciprocal(runs=int(40 * scale) or 8),
        "dynamic_ownship": lambda: experiment_dynamic_ownship(runs=int(60 * scale) or 10),
        "plane_family_dynamic": lambda: experiment_plane_family_dynamic(runs=int(100 * scale) or 15),
        "exemplar_search": experiment_exemplar_search,
        "walkthrough": experiment_walkthrough,
    }

    path = os.path.join(args.out, "experiments.json")
    selected = args.only if args.only else list(experiments)

    unknown = [name for name in selected if name not in experiments]
    if unknown:
        parser.error(f"unknown experiment(s): {', '.join(unknown)}. "
                     f"choose from: {', '.join(experiments)}")

    payload = {}
    if args.only and os.path.exists(path):
        # Merge, so re-measuring one experiment does not cost the other four.
        # The provenance stamp is rewritten because part of the file is new.
        with open(path) as handle:
            payload = json.load(handle)

    payload.update({
        "generated": datetime.datetime.now().isoformat(timespec="seconds"),
        "machine": platform.node(),
        "python": sys.version.split()[0],
        "numpy": np.__version__,
        "seed": SEED,
    })
    for name in selected:
        payload[name] = experiments[name]()

    with open(path, "w") as handle:
        json.dump(payload, handle, indent=2)
    print(f"wrote {path}: {', '.join(selected)}")

    for row in payload.get("replanning", []) if "replanning" in selected else []:
        print(f"  N={row['count']:2d} replan={str(row['replan']):5s} "
              f"collisions {row['collisions']:3d}/{row['runs']}")


if __name__ == "__main__":
    main()
