"""The virtual intruder.

The flight tests never put a second aircraft in the air. A point-mass intruder
was simulated on the companion computer and its states fed straight into the
avoidance law, so the ownship flew a real avoidance maneuver against a synthetic
threat (thesis Section 3.1.2). This keeps that arrangement.
"""

import numpy as np


class VirtualIntruder:
    """A point mass on a constant-velocity collision course.

    It is aimed at the collision point rather than given a velocity directly, so
    a scenario is specified the way the thesis specifies it: "start here, arrive
    at the conflict in `time_to_collision` seconds" (Table 3.3).
    """

    def __init__(self, start, collision_point, time_to_collision):
        self.start = np.asarray(start, dtype=float)
        self.collision_point = np.asarray(collision_point, dtype=float)
        self.time_to_collision = float(time_to_collision)
        self.velocity = (self.collision_point - self.start) / self.time_to_collision

    @classmethod
    def offset_from(cls, collision_point, offset, time_to_collision):
        """Place the intruder `offset` away from the collision point.

        This is how the campaign parameterised its runs -- the log directories
        are named for the offset, e.g. `InitPos[13 -2  7]`.
        """
        collision_point = np.asarray(collision_point, dtype=float)
        return cls(collision_point + np.asarray(offset, dtype=float),
                   collision_point, time_to_collision)

    def position(self, t):
        return self.start + self.velocity * t

    def state(self, t):
        return self.position(t), self.velocity
