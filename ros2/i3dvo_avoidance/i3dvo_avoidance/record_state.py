"""Record one aircraft's PX4 local position to CSV, for measuring an encounter.

Run one of these per aircraft container. The two files are then differenced
offline through `aas.geodesy` using each file's own `ref_lat/ref_lon/ref_alt`
header, which is what puts them in a common frame -- PX4's local frame is
per-vehicle, referenced to that vehicle's own home, and AAS spawns quad `i` at
gz pose `(2i, 2i)`, so the two frames are ~2 m apart in both north and east.

Why not read the miss distance off the avoidance node's own log: that distance
comes from `/tracks` at 1 Hz with dead reckoning in between (`ros2/README.md`),
so it is the law's *view* of the encounter, not the encounter. It is worth
recording as a cross-check and worth nothing as the measurement.

Why not the PX4 `.ulg`: that is the better record and `sim_run.sh` copies it out
on teardown, but only on teardown, which makes iterating on a scenario slow.
This is the during-the-run instrument; the ulog is the archive.
"""

import sys

import rclpy
from px4_msgs.msg import VehicleLocalPosition
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

COLUMNS = "t_us,x,y,z,vx,vy,vz,heading"


class StateRecorder(Node):

    def __init__(self, path):
        super().__init__("i3dvo_record_state")

        # Line-buffered: the recorder is stopped by a signal, not by reaching
        # the end of anything, so whatever has not reached the file when the
        # signal arrives is lost. At 100 Hz a 500-row buffer is five seconds of
        # the encounter, and the last five seconds is the part that matters.
        self.sink = open(path, "w", buffering=1)
        self.reference = None
        self.rows = 0

        qos = QoSProfile(depth=50, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(VehicleLocalPosition,
                                 "fmu/out/vehicle_local_position_v1",
                                 self.on_local_position, qos)

        self.get_logger().info(f"recording {self.get_namespace()} to {path}")

    def on_local_position(self, msg):
        # The reference is written once, as a comment, because every consumer
        # needs it to leave this vehicle's frame and nothing else carries it.
        if self.reference is None and msg.xy_global and msg.z_global:
            self.reference = (msg.ref_lat, msg.ref_lon, msg.ref_alt)
            self.sink.write(f"# ref_lat={msg.ref_lat!r} ref_lon={msg.ref_lon!r} "
                            f"ref_alt={msg.ref_alt!r}\n")
            self.sink.write(COLUMNS + "\n")

        if self.reference is None:
            return

        self.sink.write(f"{msg.timestamp},{msg.x!r},{msg.y!r},{msg.z!r},"
                        f"{msg.vx!r},{msg.vy!r},{msg.vz!r},{msg.heading!r}\n")
        self.rows += 1


def main(args=None):
    rclpy.init(args=args)

    remaining = rclpy.utilities.remove_ros_args(sys.argv)
    if len(remaining) < 2:
        print("usage: record_state.py OUTPUT.csv [--ros-args ...]", file=sys.stderr)
        rclpy.shutdown()
        return

    node = StateRecorder(remaining[1])
    rclpy.spin(node)
    node.sink.close()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
