"""Fly one AAS encounter offline, before spending twenty minutes on SITL.

`ros2/sitl_encounter.py` costs ~20 minutes a run and, on 2026-08-01, four runs
in seven VOIDed on staging rather than on the law. Every one of those was
predictable from the geometry alone: a counterfactual miss that was a near miss
rather than a breach, an intruder that settled on the wrong side, a re-aim
refused by its own guard. This module runs the same decision layer -- the real
`AvoidanceBridge`, the real `i3dvo` law -- against a kinematic model of the two
aircraft, so a staging can be rejected in a second instead of in a run.

It is a **staging tool, not evidence**. Nothing it produces may be reported as
a result; `results/aas/SITL_CRITERION.md` scores flights, and a flight is the
only thing that can be scored. What this predicts is whether a flight is worth
making.

## The two fidelity claims, and what each is worth

- **PX4's velocity loop is a first-order lag with a transport delay**, and the
  constants here are measured off a flown escape rather than guessed:
  `results/aas/sitl/baseline/drone1.csv` against the `v_target` in that run's
  `node.log`. The velocity error falls to 0.29 of its initial value 0.3 s after
  the command, 0.098 at 0.7 s and 0.036 at 1.0 s -- `tau = 0.30 s` after a
  `0.10 s` dead time, which reproduces all three to better than 0.03. This is
  an x500 quad in Gazebo under PX4 v1.17.0, and it is roughly **three times
  faster** than the ~1 s velocity time constant `sim/` measures for Chapter 2's
  Table 2.1 cascade. Encounters that Chapter 2 could not resolve in time are
  not automatically out of reach here.
- **The track picture is 1 Hz with dead reckoning**, as `aas.tracks` documents.
  Modelled exactly, and for these fixtures it is nearly free: the intruder flies
  a constant velocity, so dead-reckoning it forward is exact and the only error
  is the ownship's own motion inside the sample.

What is NOT modelled, and is therefore what a prediction can still be wrong
about: PX4's altitude-hold repeatability (~1 m per vehicle, the cause of two of
the four VOIDs), wind, EKF2 estimate bias, and the intruder's own acceleration
onto its aim. Those are the reasons a predicted PASS is a reason to fly, not a
result.
"""

from dataclasses import dataclass

import numpy as np

from i3dvo import Params

from .scenario import AvoidanceBridge
from .tracks import MAX_PROPAGATION_S, TrackState

LOOP_HZ = 50.0              # `node.py`'s control timer
TRACK_HZ = 1.0              # `/tracks`, px4_offboard.cpp:97
TAU_S = 0.30                # PX4 velocity-loop lag, measured (see the docstring)
DEAD_TIME_S = 0.10          # transport delay before the response starts


@dataclass(frozen=True)
class Staging:
    """One candidate encounter, in the terms the harness can actually command."""

    d_sens: float = 10.0
    rpz: float = 1.0
    own_speed: float = 2.0              # `cruise_ned` on the avoidance node
    intruder_speed: float = 2.0         # `speed` on i3dvo_intruder_run
    range_m: float = 60.0               # separation when the intruder is aimed
    azimuth_deg: float = 27.0           # intruder's bearing off the ownship's track
    vertical_split_m: float = 0.5       # how far the ownship flies ABOVE the intruder
    buffer_rate: float = 1.0            # the node's default (D6)
    velocity_tolerance: float = 0.25
    cruise_holds_altitude: bool = True

    def params(self):
        return Params(rpz=self.rpz, d_sens=self.d_sens, buffer_rate=self.buffer_rate)


def stage(staging):
    """Initial states: ownship heading north, intruder on a collision course.

    The intruder is placed at `range_m` on `azimuth_deg` and `vertical_split_m`
    BELOW the ownship, then given the constant velocity that takes it to where
    the ownship will be. Returns None when no such velocity exists at its speed.

    **The intercept is solved horizontally and the intruder's velocity is
    level**, because that is what the fixture flies: `i3dvo_intruder_run` issues
    a `reposition` whose `altitude` is the ownship's tracked altitude minus the
    split, so the intruder holds that altitude for the whole run-in and the
    split is preserved to the meeting point. Aiming it in three dimensions
    instead closes the split to zero on arrival, which puts the encounter under
    D12's 2 deg guard exactly when the law would otherwise engage -- and it is
    also why the counterfactual miss of a staged run comes out near the split.
    """
    p_own = np.zeros(3)
    v_own = np.array([staging.own_speed, 0.0, 0.0])

    az = np.radians(staging.azimuth_deg)
    horizontal = np.sqrt(max(staging.range_m ** 2 - staging.vertical_split_m ** 2, 0.0))
    p_int = np.array([horizontal * np.cos(az), horizontal * np.sin(az),
                      staging.vertical_split_m])

    delta = (p_own - p_int)[:2]
    a = staging.own_speed ** 2 - staging.intruder_speed ** 2
    b = 2.0 * float(delta @ v_own[:2])
    c = float(delta @ delta)

    # |delta + v_own t| = intruder_speed * t in the horizontal plane, the mirror
    # of `aas.encounter`'s intercept: when does the intruder reach the ownship?
    if abs(a) < 1e-9:
        if abs(b) < 1e-12:
            return None
        times = [-c / b]
    else:
        under_root = b ** 2 - 4.0 * a * c
        if under_root < 0.0:
            return None
        root = np.sqrt(under_root)
        times = [(-b - root) / (2.0 * a), (-b + root) / (2.0 * a)]

    positive = [t for t in times if t > 0.0]
    if not positive:
        return None

    t_meet = min(positive)
    v_int = np.zeros(3)
    v_int[:2] = (p_own[:2] + v_own[:2] * t_meet - p_int[:2]) / t_meet

    return p_own, v_own, p_int, v_int


def fly(staging, t_final=90.0):
    """Run the encounter and report what a SITL run of it would measure.

    The ownship is flown by `AvoidanceBridge` -- the same object the node uses,
    with the same re-plan gate and regime guard -- through a first-order model
    of PX4. The intruder holds its velocity, as the fixture's does.
    """
    staged = stage(staging)
    if staged is None:
        return {"staged": False,
                "reason": "no constant-speed collision course at this geometry"}

    p_own, v_own, p_int, v_int = staged
    bridge = AvoidanceBridge(params=staging.params(),
                             velocity_tolerance=staging.velocity_tolerance,
                             cruise_velocity=v_own,
                             cruise_holds_altitude=staging.cruise_holds_altitude)

    step = 1.0 / LOOP_HZ
    delay_steps = int(round(DEAD_TIME_S / step))
    commanded = [v_own.copy()] * (delay_steps + 1)

    cruise_z = float(p_own[2])
    track_position, track_velocity, track_age = p_int.copy(), v_int.copy(), 0.0

    first, detected = None, None
    separations = []
    reasons = []

    for i in range(int(round(t_final / step))):
        now = i * step
        if i == 0 or now - track_age >= 1.0 / TRACK_HZ:
            track_position, track_velocity, track_age = p_int.copy(), v_int.copy(), now

        age = min(now - track_age, MAX_PROPAGATION_S)
        track = TrackState(id=2, position=track_position + track_velocity * age,
                           velocity=track_velocity)

        decision = bridge.update(p_own, v_own, track)
        if decision.engaged and first is None:
            first = decision.solution
            detected = (p_own.copy(), v_own.copy(), p_int.copy(), now)
        # By family, as `aas.decisions` groups them: the parenthesised range in
        # "out of range (57.43 m)" would otherwise make every cycle distinct.
        family = decision.reason.split(" (")[0]
        if not decision.engaged and family not in reasons:
            reasons.append(family)

        # PX4: dead time, then a first-order lag onto the commanded velocity.
        commanded.append(np.asarray(decision.velocity, dtype=float))
        target = commanded[-(delay_steps + 1)]
        v_own = v_own + (target - v_own) * (1.0 - np.exp(-step / TAU_S))

        p_own = p_own + v_own * step
        p_int = p_int + v_int * step
        # The cruise leg pins altitude with a position setpoint (`node.publish`),
        # so z does not drift until the law first engages.
        if bridge.gates_horizontally_only():
            p_own[2] = cruise_z

        separations.append(float(np.linalg.norm(p_int - p_own)))

    result = {"staged": True, "engaged": first is not None,
              "min_separation_flown_m": min(separations),
              "hold_reasons": reasons}

    if detected is not None:
        own_at, v_at, int_at, when = detected
        # The angle `aas.encounter.approach_bearing` reports and V3 scores: it
        # is what selects the conic, and it is NOT the intruder's bearing from
        # the ownship -- on a collision course the two differ by more the faster
        # the intruder is.
        bearing = float(np.degrees(np.arccos(np.clip(
            float(v_int @ -v_at) / (np.linalg.norm(v_int) * np.linalg.norm(v_at)),
            -1.0, 1.0))))
        horizon = np.arange(0.0, 60.0, step)
        counterfactual = (int_at + np.outer(horizon, v_int)) - (own_at + np.outer(horizon, v_at))
        delta = int_at - own_at
        result.update({
            "detected_at_s": when,
            "detect_range_m": float(np.linalg.norm(delta)),
            "approach_bearing_deg": bearing,
            "time_to_cpa_s": float(np.linalg.norm(delta)
                                   / np.linalg.norm(v_at - v_int)),
            "elevation_at_detect_deg": float(np.degrees(np.arctan(
                -delta[2] / np.hypot(delta[0], delta[1])))),
            "closing_m_s": float(np.linalg.norm(v_at - v_int)),
            "min_separation_unavoided_m": float(np.min(np.linalg.norm(counterfactual, axis=1))),
            "conic": first.conic,
            "gain": first.gain,
            "turn_deg": float(np.degrees(abs(first.turn_angle))),
            "v_target": [round(float(x), 3) for x in first.v_target],
        })

    return result
