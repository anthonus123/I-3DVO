"""I-3DVO: improved 3D velocity-obstacle collision avoidance for quadrotors.

One implementation of the avoidance law, shared by the flight stack, the RL
environment and the Monte-Carlo simulation. In the original work this algorithm
existed as three drifting copies.
"""

from .avoidance import (ELLIPSE, HYPERBOLA, PLANE, Solution, classify_conic,
                        escape_velocity, optimal_plane, plane_normal)
from .velocity_obstacle import (Cone, Params, buffer_velocity, cone,
                                is_collision_imminent)

__all__ = [
    "Params", "Cone", "Solution",
    "escape_velocity", "optimal_plane", "plane_normal", "classify_conic",
    "cone", "buffer_velocity", "is_collision_imminent",
    "ELLIPSE", "HYPERBOLA", "PLANE",
]
