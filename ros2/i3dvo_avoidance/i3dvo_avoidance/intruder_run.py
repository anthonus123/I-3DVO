"""Fire the intruder's run at the ownship, aimed from live telemetry.

Run this on the INTRUDER (Drone 2) once both missions are up and the ownship is
cruising. It reads the ownship's track, solves the constant-speed intercept, and
calls `set_reposition` with a destination on the far side of the meeting point.
Then it exits: the intruder is an ordinary AAS aircraft flying an ordinary
reposition, exactly as `flight/intruder.py`'s virtual point mass was ordinary.

**Why this exists rather than a `reposition` leg in the mission YAML.** The
encounter has to be a genuine collision course, and that is a condition on
*timing*, not only on placement:

- A straight southbound pass offset laterally from the ownship's track never
  engages the law at all. Measured 2026-07-31: at 2 m of offset the two miss by
  2.06 m, `is_collision_imminent` is false at every range, and the ownship
  cruises straight through logging "not imminent". That was the shipped design.
- Firing the run on a fixed `wait` instead would mean predicting a takeoff, a
  blocking transit and a settle to within a couple of seconds. Every one of
  those is untuned, and being late by `dt` opens the miss distance by roughly
  `0.3 * dt` metres on this geometry.

Solving the intercept from the ownship's *measured* state removes both. The
mission only has to put the intruder somewhere north and off to one side; this
decides when and where to fly.

The approach bearing is what selects the conic on a collision course (measured,
see `tests/test_aas.py`): below ~8 deg off the ownship's track the section is a
hyperbola, at or above ~11 deg an ellipse. All 47 reproducible 2021 runs cut an
ellipse, so the station in `i3dvo_intruder.yaml` is placed to give ~15 deg.
"""

import time

import numpy as np
import rclpy
from ground_system_msgs.msg import SwarmObs
from px4_msgs.msg import VehicleLocalPosition
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from autopilot_interface_msgs.srv import SetReposition

from aas.encounter import approach_bearing, intercept_time
from aas.tracks import Track, to_ned

# Below this the ownship is not cruising and the intercept is meaningless.
MIN_OWN_SPEED = 0.5
# A meeting point closer than this leaves no room for the approach: the law
# needs to see the intruder from `d_sens` (10 m) out, on a settled course.
MIN_APPROACH_M = 15.0
# Sanity bound on the solved intercept. Anything longer means the two are not
# really converging.
MAX_INTERCEPT_S = 180.0
# Seconds to wait for the first usable position + track pair, on the WALL
# clock; see the note in `main` for why neither the node clock nor a spin count
# works here.
WAIT_S = 20.0


class IntruderRun(Node):

    def __init__(self):
        super().__init__("i3dvo_intruder_run")

        self.declare_parameter("speed", 2.0)
        self.declare_parameter("overshoot", 2.0)
        # Metres this drone flies BELOW the ownship, measured from the
        # ownship's own track rather than assumed from two takeoff altitudes.
        # See `fire`.
        self.declare_parameter("vertical_split", 0.5)

        self.speed = self.get_parameter("speed").value
        self.overshoot = self.get_parameter("overshoot").value
        self.vertical_split = self.get_parameter("vertical_split").value

        self.own_id = _drone_id_from_namespace(self.get_namespace())
        self.position = None
        self.reference = None
        self.tracks = []
        self.tracks_stamp = None

        qos = QoSProfile(depth=10, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(VehicleLocalPosition,
                                 "fmu/out/vehicle_local_position_v1",
                                 self.on_local_position, qos)
        self.create_subscription(SwarmObs, "/tracks", self.on_tracks, qos)

        self.client = self.create_client(SetReposition, "set_reposition")

    def on_local_position(self, msg):
        self.position = np.array([msg.x, msg.y, msg.z])
        if msg.xy_global and msg.z_global:
            self.reference = (msg.ref_lat, msg.ref_lon, msg.ref_alt)

    def on_tracks(self, msg):
        self.tracks = [
            Track(id=t.id, lat_deg=t.latitude_deg, lon_deg=t.longitude_deg,
                  alt_m=t.altitude_m,
                  v_ned=np.array([t.velocity_n_m_s, t.velocity_e_m_s,
                                  t.velocity_d_m_s]))
            for t in msg.tracks
        ]
        self.tracks_stamp = self.get_clock().now()

    def ownship(self):
        """The ownship's state in this drone's local NED, or None."""
        if self.reference is None or not self.tracks:
            return None

        age_s = (self.get_clock().now() - self.tracks_stamp).nanoseconds * 1e-9
        others = [to_ned(t, self.reference, age_s) for t in self.tracks
                  if t.id != self.own_id]
        if not others:
            return None

        return min(others, key=lambda s: float(np.linalg.norm(s.position - self.position)))

    def solve(self, own):
        """The reposition destination that puts this drone on `own`, or None."""
        delta = own.position[:2] - self.position[:2]
        v_own = own.velocity[:2]

        if float(np.linalg.norm(v_own)) < MIN_OWN_SPEED:
            self.get_logger().error(
                f"ownship is not cruising (|v|={np.linalg.norm(v_own):.2f} m/s); "
                f"start its offboard leg first")
            return None

        t = intercept_time(delta, v_own, self.speed)
        if t is None or t > MAX_INTERCEPT_S:
            self.get_logger().error(
                f"no usable intercept at {self.speed} m/s (t={t}); the ownship "
                f"is not converging on this station")
            return None

        meet = own.position[:2] + v_own * t
        approach = float(np.linalg.norm(meet - self.position[:2]))
        if approach < MIN_APPROACH_M:
            self.get_logger().error(
                f"meeting point is only {approach:.1f} m away, under the "
                f"{MIN_APPROACH_M} m needed for a settled approach; the ownship "
                f"has already come too far north")
            return None

        bearing = approach_bearing(self.position[:2], meet, v_own)

        self.get_logger().info(
            f"intercept in {t:.1f} s at N={meet[0]:+.1f} E={meet[1]:+.1f} "
            f"(local), {approach:.1f} m out, bearing {bearing:.1f} deg off the "
            f"ownship's track -> "
            f"{'ellipse' if bearing >= 11.0 else 'HYPERBOLA (uncovered branch)'}")

        # Fly through the meeting point rather than to it, so the intruder is
        # still at speed when the two are closest instead of decelerating onto
        # the ownship.
        return self.position[:2] + self.overshoot * (meet - self.position[:2])

    def fire(self, destination, own):
        """Reposition onto the intercept, `vertical_split` below the ownship.

        The altitude is taken from the ownship's TRACK, not from this drone's
        own current altitude and not from the mission's `takeoff_altitude`.
        Measured 2026-08-01 across four SITL runs: the two aircraft settle
        within about a metre of their commanded altitudes, and independently --
        one run put the intruder 0.99 m high, which inverted a 0.5 m split and
        left the intruder *above* the ownship. That destroys the encounter
        twice over: the escape is upward-only (D2), so the ownship climbs
        toward the intruder, and the vertical miss alone exceeds `rpz`, so
        there was no conflict to resolve.

        The usable band is narrow -- D12's guard needs the elevation above
        ~2 deg, which at 10 m is 0.35 m, and a conflict needs the miss under
        `rpz = 1 m` -- so roughly 0.35-1.0 m, against a metre of per-vehicle
        altitude error. Differencing against the tracked ownship removes both
        vehicles' errors at once and leaves only the track's own accuracy.
        This is the same move that fixed the timing: measure the relative
        quantity instead of predicting it from two absolute ones.
        """
        request = SetReposition.Request()
        request.north = float(destination[0])
        request.east = float(destination[1])
        request.altitude = float(-(own.position[2] + self.vertical_split))

        self.get_logger().info(
            f"altitude {request.altitude:.2f} m, from the ownship's tracked "
            f"{-own.position[2]:.2f} m less a {self.vertical_split:.2f} m split "
            f"(this drone is at {-self.position[2]:.2f} m)")

        self.get_logger().info(
            f"reposition: north {request.north:+.1f} east {request.east:+.1f} "
            f"altitude {request.altitude:.1f}")

        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)

        if not future.done():
            self.get_logger().error("set_reposition did not answer in 10 s")
            return False

        response = future.result()
        if not response.success:
            self.get_logger().error(f"set_reposition refused: {response.message}")
            return False

        self.get_logger().info("intruder is running at the ownship")
        return True


def _drone_id_from_namespace(namespace):
    """Recover N from a `/DroneN` namespace, or -1. As px4_offboard.cpp:17-24."""
    marker = namespace.find("Drone")
    if marker == -1:
        return -1

    digits = namespace[marker + len("Drone"):]
    if not digits.isdigit():
        return -1

    return int(digits)


def main(args=None):
    rclpy.init(args=args)
    node = IntruderRun()

    if not node.client.wait_for_service(timeout_sec=10.0):
        node.get_logger().error("set_reposition service never appeared")
        node.destroy_node()
        rclpy.shutdown()
        return

    # Both inputs are needed before anything can be solved: this drone's own
    # local position (and its LLA reference) and at least one track. The wait
    # is on the WALL clock, and both obvious alternatives were tried against
    # SITL and failed silently, in the same way, on the first run:
    #
    # - `get_clock()` under `use_sim_time` reads 0 until the first `/clock`
    #   message arrives and then jumps to simulator time, so a deadline
    #   computed at construction is already in the past when the loop first
    #   checks it. The loop exits immediately, reporting "no ownship track".
    # - A spin COUNT fails for a different reason: `spin_once` returns after
    #   one callback, and `/clock` and the 100 Hz local position between them
    #   consume every slot long before a 1 Hz `/tracks` message is serviced.
    #   Seventy-five spins is well under a second of real time here.
    own = None
    deadline = time.monotonic() + WAIT_S
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        if node.position is not None:
            own = node.ownship()
            if own is not None:
                break

    if own is None:
        node.get_logger().error(
            "no ownship track -- is the ground container up, and "
            "is the other aircraft flying?")
    else:
        destination = node.solve(own)
        if destination is not None:
            node.fire(destination, own)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
