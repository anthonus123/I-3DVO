"""I-3DVO: improved 3D velocity-obstacle collision avoidance for quadrotors.

One implementation of the avoidance law, shared by the flight stack, the RL
environment and the Monte-Carlo simulation. In the original work this algorithm
existed as three drifting copies.
"""

from .avoidance import (ELLIPSE, HYPERBOLA, PLANE, Solution, classify_conic,
                        conic_curve, discriminant, dynamics_heuristic,
                        ellipse_turns, escape_velocity,
                        hyperbola_bounding_lines, line_circle_intersection,
                        optimal_plane, plane_normal, turn_circle)
from .velocity_obstacle import (Cone, Params, buffer_velocity, cone,
                                is_collision_imminent)

__all__ = [
    # The law, and the one call most users need.
    "Params", "Cone", "Solution", "escape_velocity",
    "ELLIPSE", "HYPERBOLA", "PLANE",
    # Section 2.1: the collision cone and the imminence test.
    "cone", "buffer_velocity", "is_collision_imminent",
    # Section 2.2: plane selection and conic classification.
    "optimal_plane", "plane_normal", "classify_conic",
    # Shared geometry -- `sim.velocity_obstacle` (the Chapter 2 member of the
    # family) imports these rather than copying them. Changing a signature here
    # changes Chapter 2's numbers too.
    "conic_curve", "turn_circle", "ellipse_turns", "hyperbola_bounding_lines",
    "discriminant", "line_circle_intersection", "dynamics_heuristic",
]
