"""The I-3DVO engagement policy, independent of ROS.

This is the whole decision layer: preconditions, the validated-regime guard, the
re-plan gate, and the held target. `ros2/i3dvo_avoidance/i3dvo_avoidance/node.py`
is a thin shell around it, so everything here is testable without ROS 2 or a
simulator -- the same split as `rl/scenario.py` against `rl/env.py`.

The re-plan gate deserves its name: `CLAUDE.md` records that the Chapter 2
equivalent (`ode4.m`'s 1e-5 threshold) and the Chapter 4 equivalent (Eq (4.4),
divergence D13) both did far more to the results than their authors intended.
It is exposed here rather than buried.
"""

from dataclasses import dataclass

import numpy as np

from i3dvo import Params, escape_velocity

# Below this elevation the optimal-plane formula is effectively singular (D12).
MIN_ELEVATION_DEG = 2.0


@dataclass(frozen=True)
class Decision:
    """What the bridge wants commanded, and why."""

    velocity: np.ndarray        # NED target velocity to stream to PX4
    engaged: bool               # did the law issue this, or is it a held target?
    reason: str                 # why not engaged; "" when engaged
    solution: object = None     # the i3dvo Solution, when one was computed


def regime_reason(own_position, intruder_position, min_elevation_deg=MIN_ELEVATION_DEG):
    """Why this geometry is outside the regime the thesis validated, or None.

    The flight campaign only ever flew the ownship at an intruder ahead of it
    (positive `delta_x`) with a deliberate elevation offset, so two defects the
    port reproduces faithfully were never exercised:

    - **D8** -- `elevation_azimuth` uses plain `arctan(dy/dx)`, which loses the
      quadrant once `delta_x < 0`. The azimuth, and so the avoidance plane, is
      then simply wrong.
    - **D12** -- `optimal_plane` divides by `sin(theta)`, so a level encounter
      collapses the "optimal" plane to a fixed vertical one regardless of
      azimuth. Level encounters are the common case in AAS.

    Neither is fixed here: fixing them in `i3dvo/` would break the 47-run
    bit-exact reproduction of the 2021 logs. They are detected and reported
    instead, so a run that leaves the validated regime says so in its log.
    """
    delta = np.asarray(intruder_position, dtype=float) - np.asarray(own_position, dtype=float)
    xy_norm = float(np.hypot(delta[0], delta[1]))

    if xy_norm == 0.0:
        return "intruder directly overhead: azimuth undefined"

    if delta[0] <= 0.0:
        return "intruder not ahead (delta_x <= 0): azimuth quadrant lost, D8"

    elevation_deg = float(np.degrees(np.arctan(-delta[2] / xy_norm)))
    if abs(elevation_deg) < min_elevation_deg:
        return (f"near-level encounter ({elevation_deg:+.2f} deg): "
                f"optimal plane singular, D12")

    return None


def precondition_reason(own_position, own_velocity, intruder_position,
                        intruder_velocity, params):
    """Why the collision cone cannot be built for this state, or None.

    These are not divergences, just the domain of the algebra: the cone needs
    the intruder outside the protected zone, and the imminence test and the turn
    circle both need a non-zero speed.
    """
    d_oi = float(np.linalg.norm(np.asarray(intruder_position, dtype=float)
                                - np.asarray(own_position, dtype=float)))

    if d_oi <= params.rpz:
        return f"separation {d_oi:.2f} m is inside the protected zone"

    if float(np.linalg.norm(own_velocity)) == 0.0:
        return "ownship is stationary: no turn circle"

    v_rel = np.asarray(own_velocity, dtype=float) - np.asarray(intruder_velocity, dtype=float)
    if float(np.linalg.norm(v_rel)) == 0.0:
        return "zero relative velocity: imminence test undefined"

    return None


class AvoidanceBridge:
    """Holds the commanded target between re-plans and decides when to re-solve."""

    def __init__(self, params=None, velocity_tolerance=0.25,
                 min_elevation_deg=MIN_ELEVATION_DEG, cruise_velocity=None,
                 cruise_holds_altitude=True):
        self.params = params or Params()
        self.velocity_tolerance = velocity_tolerance
        self.min_elevation_deg = min_elevation_deg
        self.cruise_velocity = (None if cruise_velocity is None
                                else np.asarray(cruise_velocity, dtype=float))
        # True while the cruise leg is flown with a POSITION setpoint on z --
        # see `node.publish`. The node reads `engaged_ever` from here rather
        # than tracking it separately, so the two cannot disagree about which
        # axes are under velocity control.
        self.cruise_holds_altitude = cruise_holds_altitude
        self.engaged_ever = False
        self.v_target = None

    def update(self, own_position, own_velocity, intruder):
        """One control cycle. `intruder` is a `TrackState`, or None if no track."""
        own_velocity = np.asarray(own_velocity, dtype=float)

        # The first cycle seeds the target. With no `cruise_velocity` it adopts
        # the current velocity, so the re-plan gate below passes immediately
        # rather than waiting for a target that was never set.
        #
        # Under AAS the ownship is *hovering* when offboard is handed over, so
        # adopting the current velocity would command a hover and the encounter
        # would never happen: the node is the reference generator, and nothing
        # else is flying the aircraft. `cruise_velocity` puts it on its leg, the
        # way Chapter 3's mission accelerated onto the collision course before
        # the avoidance loop took over (`flight/mission.py`).
        if self.v_target is None:
            self.v_target = (own_velocity.copy() if self.cruise_velocity is None
                             else self.cruise_velocity.copy())

        if intruder is None:
            return Decision(self.v_target, False, "no track")

        d_oi = float(np.linalg.norm(intruder.position - np.asarray(own_position, dtype=float)))
        if d_oi > self.params.d_sens:
            return Decision(self.v_target, False, f"out of range ({d_oi:.2f} m)")

        # The re-plan gate. Chapter 3 used 0.25 m/s for tests 19-23; re-solving
        # before the vehicle has settled makes it chase a target it never
        # reaches. Set to np.inf to re-plan every cycle.
        #
        # The gate asks whether the vehicle has converged onto the velocity that
        # was COMMANDED, so it must only look at axes that were. While the
        # cruise holds altitude with a position setpoint, z was not commanded as
        # a velocity, and including it compares a target against an estimate
        # that is free to carry a bias.
        #
        # That is not hypothetical. Measured in SITL 2026-07-31: with altitude
        # held flat to 2 cm over 30 s, PX4 still reported `vz ~ +0.25 m/s`. On
        # the run that engaged the bias was 0.15 and the gate opened; on the
        # next it was 0.26 against a 0.25 tolerance and the law NEVER RAN --
        # through a designed collision, with the heartbeat logging
        # "settling onto previous target" the whole way in. Whether the
        # avoidance law executes at all was being decided by estimator bias.
        # This is the third convergence gate in this thesis to do far more than
        # it looks; see CLAUDE.md on `ode4.m`'s 1e-5 and Eq (4.4)'s D13.
        gated = slice(0, 2) if self.gates_horizontally_only() else slice(0, 3)
        if float(np.linalg.norm((self.v_target - own_velocity)[gated])) >= self.velocity_tolerance:
            return Decision(self.v_target, False, "settling onto previous target")

        reason = precondition_reason(own_position, own_velocity, intruder.position,
                                     intruder.velocity, self.params)
        if reason is not None:
            return Decision(self.v_target, False, reason)

        reason = regime_reason(own_position, intruder.position, self.min_elevation_deg)
        if reason is not None:
            return Decision(self.v_target, False, reason)

        solution = escape_velocity(own_position, own_velocity, intruder.position,
                                   intruder.velocity, self.params,
                                   v_current_target=self.v_target)

        # D14: a degenerate solve holds the previous target rather than
        # commanding NaN, which is what the original would have done.
        if not solution.engaged:
            held = "degenerate solve" if solution.degenerate else "not imminent"
            return Decision(self.v_target, False, held, solution)

        self.v_target = solution.v_target
        self.engaged_ever = True

        return Decision(self.v_target, True, "", solution)

    def gates_horizontally_only(self):
        """Is z outside velocity control right now? Then keep it out of the gate.

        True exactly while the cruise leg holds altitude with a position
        setpoint, which is until the law first engages. `node.publish` keys the
        altitude hold off this same call.
        """
        return self.cruise_holds_altitude and not self.engaged_ever
