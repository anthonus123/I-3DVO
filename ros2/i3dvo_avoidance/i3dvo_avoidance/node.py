"""ROS 2 node streaming I-3DVO escape velocities to PX4 inside AAS.

The node is a shell: all the decision logic lives in `aas.scenario`, which
imports no ROS. It substitutes itself for AAS's own reference generator without
patching AAS, using three facts established by reading that source:

1. `/fmu/in/offboard_control_mode` and `/fmu/in/trajectory_setpoint` are both in
   the uXRCE-DDS bridge's `subscriptions` list
   (`simulation_resources/patches/dds_topics.yaml:112,130`), so any DDS
   participant may publish them. AAS's `px4_offboard.cpp:44-47` uses exactly
   these relative names and holds no privileged position.
2. Requesting a `controller_name` that AAS does not know sends
   `px4_offboard.cpp:181-185` down its failsafe branch: `active_controller_func_`
   is left null and the offboard loop publishes nothing at all. So there is no
   competing publisher while `CONTROLLER_NAME` is active.
3. `px4_interface.cpp:598-623` raises `/offboard_flag` immediately but commands
   PX4 into OFFBOARD only one second later -- "1sec after the beginning of the
   reference stream". That grace period is what lets this node establish its
   stream in time, and it is why the node keys off the flag.

`autopilot_interface` still owns arming, takeoff, the mode switch and landing;
only the reference generation is ours.
"""

import numpy as np
import rclpy
from ground_system_msgs.msg import SwarmObs
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleLocalPosition
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from autopilot_interface_msgs.msg import OffboardFlag

from aas.scenario import AvoidanceBridge
from aas.tracks import Track, nearest_intruder, to_ned
from i3dvo import Params

# The mission must request this name. AAS does not have it in `controller_map_`,
# which is precisely what keeps its own controller silent.
CONTROLLER_NAME = "i3dvo"

LOOP_HZ = 50            # matches `offboard_loop_frequency` in px4_offboard.cpp
MODE_DIVISOR = 5        # OffboardControlMode at 10 Hz, as AAS does


def _drone_id_from_namespace(namespace):
    """Recover N from a `/DroneN` namespace, or -1. As px4_offboard.cpp:17-24."""
    marker = namespace.find("Drone")
    if marker == -1:
        return -1

    digits = namespace[marker + len("Drone"):]
    if not digits.isdigit():
        return -1

    return int(digits)


class I3DVOAvoidanceNode(Node):

    def __init__(self):
        super().__init__("i3dvo_avoidance")

        self.declare_parameter("rpz", 1.0)
        self.declare_parameter("d_sens", 10.0)
        self.declare_parameter("buffer_rate", 1.0)
        self.declare_parameter("velocity_tolerance", 0.25)
        # The cruise leg the ownship flies until the law turns it, NED m/s. The
        # node owns the setpoint stream for the whole offboard action, so if it
        # did not command this the ownship would hover where the mission handed
        # over and the intruder would pass by unopposed. North, because the
        # regime guard's "intruder ahead" test is `delta_x > 0` under D1.
        self.declare_parameter("cruise_ned", [2.0, 0.0, 0.0])
        # Whether the cruise leg pins altitude with a position setpoint, which
        # also takes z out of the re-plan gate (`AvoidanceBridge` keys both off
        # the one flag). False is the *faithful* form of Chapter 3's tolerance
        # -- three axes, pure velocity control -- and it is a parameter rather
        # than a constant because that is the comparison `SITL_CRITERION.md`'s
        # `gate_3axis` scenario exists to make. See `publish` for what the
        # altitude hold is protecting against.
        self.declare_parameter("cruise_holds_altitude", True)

        params = Params(
            rpz=self.get_parameter("rpz").value,
            d_sens=self.get_parameter("d_sens").value,
            buffer_rate=self.get_parameter("buffer_rate").value,
        )
        cruise = np.array(self.get_parameter("cruise_ned").value, dtype=float)
        self.bridge = AvoidanceBridge(
            params,
            velocity_tolerance=self.get_parameter("velocity_tolerance").value,
            cruise_velocity=cruise,
            cruise_holds_altitude=self.get_parameter("cruise_holds_altitude").value,
        )

        self.own_id = _drone_id_from_namespace(self.get_namespace())
        if self.own_id == -1:
            self.get_logger().error(
                f"Could not parse drone ID from namespace "
                f"'{self.get_namespace()}'; track selection will not work.")

        # State filled by the subscriptions.
        self.position = None
        self.velocity = None
        self.reference = None       # (ref_lat, ref_lon, ref_alt) for the tracks
        self.tracks = []
        self.tracks_stamp = None
        self.offboard_active = False
        self.loop_count = 0
        self.last_reason = None
        # Altitude to pin the cruise leg to. Whether the pin is still on is
        # `self.bridge.gates_horizontally_only()`, which is the same condition
        # the bridge uses to decide which axes its re-plan gate looks at -- one
        # source of truth, because the two must not disagree about which axes
        # are under velocity control. See `publish`.
        self.cruise_z = None

        # Both profiles are pinned to match AAS's own exactly: BEST_EFFORT for
        # subscriptions (`px4_offboard.cpp:70-71`), and RELIABLE +
        # TRANSIENT_LOCAL for publications, which is what `rclcpp::QoS(10)`
        # resolves to there before it overrides durability (`:41-47`). Leaving
        # reliability unset is not worth the risk: a publisher offering less
        # than a subscriber requests is a QoS incompatibility, and ROS 2
        # signals that with total silence and no error -- indistinguishable
        # from PX4 simply refusing offboard.
        sub_qos = QoSProfile(depth=10, history=HistoryPolicy.KEEP_LAST,
                             reliability=ReliabilityPolicy.BEST_EFFORT)
        pub_qos = QoSProfile(depth=10, history=HistoryPolicy.KEEP_LAST,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self.create_subscription(VehicleLocalPosition,
                                 "fmu/out/vehicle_local_position_v1",
                                 self.on_local_position, sub_qos)
        self.create_subscription(SwarmObs, "/tracks", self.on_tracks, sub_qos)
        self.create_subscription(OffboardFlag, "/offboard_flag",
                                 self.on_offboard_flag, sub_qos)

        self.mode_pub = self.create_publisher(
            OffboardControlMode, "fmu/in/offboard_control_mode", pub_qos)
        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint, "fmu/in/trajectory_setpoint", pub_qos)

        self.create_timer(1.0 / LOOP_HZ, self.on_loop)

        self.get_logger().info(
            f"I-3DVO referencing as '{CONTROLLER_NAME}' "
            f"(rpz={params.rpz} m, d_sens={params.d_sens} m, "
            f"buffer_rate={params.buffer_rate}, "
            f"velocity_tolerance={self.bridge.velocity_tolerance} m/s, "
            f"cruise_ned={list(cruise)}, "
            f"cruise_holds_altitude={self.bridge.cruise_holds_altitude})")

    # -- subscriptions ----------------------------------------------------

    def on_local_position(self, msg):
        self.position = np.array([msg.x, msg.y, msg.z])
        self.velocity = np.array([msg.vx, msg.vy, msg.vz])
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

    def on_offboard_flag(self, msg):
        self.offboard_active = msg.is_active and msg.controller_name == CONTROLLER_NAME

    # -- the loop ---------------------------------------------------------

    def resolve_intruder(self):
        """Nearest track in local NED, dead-reckoned to now. None if unusable."""
        if self.reference is None or not self.tracks:
            return None

        age_s = (self.get_clock().now() - self.tracks_stamp).nanoseconds * 1e-9
        states = [to_ned(t, self.reference, age_s) for t in self.tracks]

        return nearest_intruder(self.position, states, self.own_id)

    def on_loop(self):
        if not self.offboard_active:
            return

        if self.position is None or self.velocity is None:
            self.get_logger().warn("No local position yet; not referencing.",
                                   throttle_duration_sec=2.0)
            return

        decision = self.bridge.update(self.position, self.velocity,
                                      self.resolve_intruder())

        if self.cruise_z is None:
            self.cruise_z = float(self.position[2])

        if decision.engaged:
            s = decision.solution
            self.get_logger().info(
                f"{s.conic} turn={s.turn_angle:+.3f} rad k={s.gain} "
                f"v_target={np.round(decision.velocity, 3)}")
        else:
            if decision.reason != self.last_reason:
                # On change: at 50 Hz this would otherwise flood the log.
                self.get_logger().info(f"holding: {decision.reason}")
            # Plus a heartbeat, so a hold that never resolves is visible as a
            # hold rather than as silence. "settling onto previous target" is
            # the one that can stick: it clears only once PX4 tracks the
            # commanded velocity to within `velocity_tolerance`, and if it
            # never does, the law never re-solves and nothing says so.
            self.get_logger().info(
                f"holding: {decision.reason} "
                f"(|v-v_targ|={np.linalg.norm(decision.velocity - self.velocity):.3f})",
                throttle_duration_sec=2.0)
        self.last_reason = None if decision.engaged else decision.reason

        self.publish(decision.velocity)

    def publish(self, v_target):
        """Stream one setpoint. The cruise leg pins altitude; the escape does not.

        Measured on this box, 2026-07-31: with all three axes under pure
        velocity control, a commanded `vz = 0` still climbed at ~0.09 m/s --
        7 m over an 80 s cruise. That is fatal to this scenario and to nothing
        else in the repo: the usable elevation band is roughly 0.3-1.0 m of
        vertical separation (below it D12's guard fires, above it the two miss),
        so a drift of 1.8 m over the ~20 s run-in destroys the encounter before
        the law ever sees it.

        So the *cruise* -- which is scaffolding, not thesis content -- is flown
        with a position setpoint on z and velocity on the horizontal axes, which
        PX4 supports per-axis. The moment the law engages, z reverts to pure
        velocity, because the escape velocity's vertical component is the whole
        point of contribution #3 and must not be fought by an altitude hold.
        Nothing in `i3dvo/` or `aas/` is touched by this; it is entirely how the
        reference is expressed to PX4.
        """
        stamp = int(self.get_clock().now().nanoseconds / 1000)  # PX4 wants us
        hold_altitude = (self.bridge.gates_horizontally_only()
                         and self.cruise_z is not None)

        setpoint = TrajectorySetpoint()
        setpoint.timestamp = stamp
        setpoint.position = [np.nan, np.nan,
                             self.cruise_z if hold_altitude else np.nan]
        setpoint.velocity = [float(v_target[0]), float(v_target[1]),
                             np.nan if hold_altitude else float(v_target[2])]
        setpoint.acceleration = [np.nan, np.nan, np.nan]
        setpoint.jerk = [np.nan, np.nan, np.nan]
        # Yaw held north, as Chapter 3 did with `VelocityNedYaw(*v_target, 0.0)`.
        setpoint.yaw = 0.0
        setpoint.yawspeed = np.nan
        self.setpoint_pub.publish(setpoint)

        self.loop_count += 1
        if self.loop_count % MODE_DIVISOR == 0:
            mode = OffboardControlMode()
            mode.timestamp = stamp
            mode.position = hold_altitude
            mode.velocity = True
            mode.acceleration = False
            mode.attitude = False
            mode.body_rate = False
            self.mode_pub.publish(mode)


def main(args=None):
    rclpy.init(args=args)
    node = I3DVOAvoidanceNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
