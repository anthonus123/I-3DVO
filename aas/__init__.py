"""Bridge from I-3DVO to Jacopo Panerati's aerial-autonomy-stack.

ROS-free by design: everything here is plain numpy so it can be unit-tested
without ROS 2, Gazebo or PX4. The ROS 2 node that uses it lives in
`ros2/i3dvo_avoidance/`, and the stack itself is pinned as a submodule at
`third_party/aerial-autonomy-stack`.
"""

from .criterion import (FAIL, PASS, RECORDED, SCENARIOS, VOID, Check, Scenario,
                        Verdict, score)
from .decisions import (DecisionLog, Engagement, Hold, parse_node_log,
                        reason_family, summarise)
from .encounter import approach_bearing, intercept_time
from .geodesy import geodetic_to_ecef, geodetic_to_ned
from .scenario import (MIN_ELEVATION_DEG, AvoidanceBridge, Decision,
                       precondition_reason, regime_reason)
from .tracks import (MAX_PROPAGATION_S, Track, TrackState, nearest_intruder,
                     to_ned)

__all__ = [
    "AvoidanceBridge", "Decision",
    "regime_reason", "precondition_reason", "MIN_ELEVATION_DEG",
    "Track", "TrackState", "to_ned", "nearest_intruder", "MAX_PROPAGATION_S",
    "geodetic_to_ned", "geodetic_to_ecef",
    "intercept_time", "approach_bearing",
    # Reading a flown encounter back, and scoring it against
    # `results/aas/SITL_CRITERION.md`.
    "parse_node_log", "summarise", "reason_family",
    "DecisionLog", "Engagement", "Hold",
    "SCENARIOS", "Scenario", "score", "Verdict", "Check",
    "PASS", "FAIL", "VOID", "RECORDED",
]
