"""Turning an aerial-autonomy-stack track picture into I-3DVO inputs.

AAS publishes `/tracks` (`ground_system_msgs/SwarmObs`, a list of `DroneObs`)
at **1 Hz** -- `px4_offboard.cpp:97`. That is far coarser than the 20 Hz
telemetry the Chapter 3 flight loop ran on, so tracks are dead-reckoned forward
between updates, as AAS's own `traj_ref_predictive_rendezvous` does.

The thesis law is strictly pairwise: one ownship, one intruder. With several
tracks in range the nearest is chosen, which is the standard reduction and is
*not* something the thesis validates.

Altitude datum: `DroneObs.altitude_m` is AMSL when the swarm is PX4
(`state_sharing_node.cpp:92`) and ellipsoidal when it is ArduPilot (`:109`).
Either is fine on its own, because `i3dvo.escape_velocity` only ever uses
`x_int - x_own` and a common offset cancels. A mixed-autopilot swarm would not
cancel and is not supported.
"""

from dataclasses import dataclass

import numpy as np

from .geodesy import geodetic_to_ned

# AAS clamps its own track extrapolation to 2 s (`px4_offboard.cpp:438`); past
# that the track is too stale to be worth propagating.
MAX_PROPAGATION_S = 2.0


@dataclass(frozen=True)
class Track:
    """One `DroneObs` record, autopilot-agnostic and ROS-free."""

    id: int
    lat_deg: float
    lon_deg: float
    alt_m: float
    v_ned: np.ndarray


@dataclass(frozen=True)
class TrackState:
    """A track resolved into the ownship's local NED frame."""

    id: int
    position: np.ndarray
    velocity: np.ndarray


def to_ned(track, reference, age_s=0.0):
    """Resolve one track against `reference` = (ref_lat, ref_lon, ref_alt).

    `age_s` dead-reckons the track forward to now; see `MAX_PROPAGATION_S`.
    """
    position = geodetic_to_ned(track.lat_deg, track.lon_deg, track.alt_m,
                               reference[0], reference[1], reference[2])
    velocity = np.asarray(track.v_ned, dtype=float)

    dt = min(max(age_s, 0.0), MAX_PROPAGATION_S)

    return TrackState(id=track.id, position=position + velocity * dt,
                      velocity=velocity)


def nearest_intruder(own_position, states, own_id):
    """The closest track that is not the ownship, or None if there is none.

    `own_id` comes from the node's `/Drone<N>` namespace, the same way
    `px4_offboard.cpp:20` recovers it.
    """
    others = [s for s in states if s.id != own_id]
    if not others:
        return None

    return min(others,
               key=lambda s: float(np.linalg.norm(s.position - own_position)))
