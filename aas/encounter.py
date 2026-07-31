"""Staging an encounter for the law to solve -- as opposed to solving it.

`scenario.py` decides what to command once two aircraft are converging. This
decides how to get them converging in the first place, which turned out to be
the harder half in simulation and is where the first SITL attempt failed.

The distinction that matters, and it is not a fine one:

- A **straight pass** -- both aircraft flying constant headings, offset
  laterally -- is not a conflict, however small the offset looks. The two miss
  by `hypot(lateral, vertical)` and `is_collision_imminent` is false the whole
  way in, so the law never engages. This is what `ros2/missions/` used to fly.
- A **collision course** -- the intruder aimed at where the ownship will be --
  is a conflict, and on one the conic is selected by the APPROACH BEARING,
  nothing else. Measured in `tests/test_aas.py`.

The two are easy to confuse because both are described as "a lateral offset":
one puts the offset in the track, the other in the position at a fixed range.
"""

import numpy as np


def intercept_time(delta, target_velocity, speed):
    """When a body at `speed` reaches a target `delta` away moving `target_velocity`.

    Solves `|delta + target_velocity * t| = speed * t`, i.e.
    `(|v|^2 - s^2) t^2 + 2 (delta . v) t + |delta|^2 = 0`, and returns the
    smallest positive root, or None if there is none.

    The equal-speed case is the normal one here -- both aircraft fly the same
    2 m/s the 2021 campaign used -- and it degenerates to a linear equation, so
    it is solved as one rather than left to a quadratic formula dividing by ~0.
    """
    delta = np.asarray(delta, dtype=float)
    target_velocity = np.asarray(target_velocity, dtype=float)

    a = float(target_velocity @ target_velocity) - speed ** 2
    b = 2.0 * float(delta @ target_velocity)
    c = float(delta @ delta)

    if abs(a) < 1e-6:
        if abs(b) < 1e-9:
            return None
        t = -c / b
        return t if t > 0.0 else None

    discriminant = b ** 2 - 4.0 * a * c
    if discriminant < 0.0:
        return None

    roots = [r for r in ((-b - np.sqrt(discriminant)) / (2.0 * a),
                         (-b + np.sqrt(discriminant)) / (2.0 * a)) if r > 0.0]

    return min(roots) if roots else None


def approach_bearing(intruder_position, meeting_point, own_velocity):
    """Degrees between the intruder's run-in and the ownship's reversed heading.

    Zero is a pure head-on. This is the angle that selects the conic on a
    collision course: below ~8 deg the section is a hyperbola -- the branch with
    no golden-log coverage -- and at or above ~11 deg an ellipse, which is what
    all 47 reproducible 2021 runs cut.
    """
    run_in = np.asarray(meeting_point, dtype=float) - np.asarray(intruder_position, dtype=float)
    own_velocity = np.asarray(own_velocity, dtype=float)

    lengths = float(np.linalg.norm(run_in)) * float(np.linalg.norm(own_velocity))
    if lengths == 0.0:
        return None

    return float(np.degrees(np.arccos(np.clip(
        float(run_in @ -own_velocity) / lengths, -1.0, 1.0))))
