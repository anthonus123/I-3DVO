"""Multi-intruder extension of the I-3DVO avoidance law.

The thesis's law is strictly pairwise. This package keeps its geometry -- the
collision cone, the buffered intruder velocity, the speed-preserving escape --
and replaces the part that does not extend: the choice of a single avoidance
plane. See `obstacle.py` for why, and `policy.py` for what replaces it.

Nothing here modifies `i3dvo/`, whose value is the bit-exact reproduction of
47 recorded 2021 runs; it is the reference the N = 1 case is checked against.
"""

from .obstacle import Obstacle, any_contains, build, cone_half_angle
from .policy import Choice, select
from .scenario import Encounter, sample_encounter
from .simulate import Outcome, run

__all__ = [
    "Obstacle", "build", "any_contains", "cone_half_angle",
    "Choice", "select",
    "Encounter", "sample_encounter",
    "Outcome", "run",
]
