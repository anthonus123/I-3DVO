"""Velocity obstacles for several intruders at once, in absolute velocity space.

The thesis solves one intruder at a time and works in a *plane*: it picks the
avoidance plane whose conic section is closest to a circle (Eq 2.24/2.25), cuts
the collision cone with it, and searches a turn circle in that plane. With N
intruders that construction has nowhere to stand -- each intruder prefers a
different plane, and there is in general no plane optimal for all of them.

So this module drops the plane and works with the obstacles directly. For
intruder `j` at relative position `d_j` with buffered velocity `v_j`, the
forbidden set of ownship velocities is the translated cone

    VO_j = { v : angle(v - v_j, d_j) < alpha_j },   alpha_j = arcsin(r_pz / |d_j|)

and an ownship velocity is safe iff it lies outside **every** `VO_j`. The
feasible set is the complement of a union of cones: non-convex, possibly
disconnected, and possibly empty. That is the whole difficulty, and it is why
the single-intruder machinery does not simply extend.

**D7 is deliberately not reproduced.** `i3dvo.is_collision_imminent` compares
`abs(cos)` against `abs(cos(alpha_vo))`, so it also fires when the relative
velocity points *away* from the intruder. Eq (2.5) is signed, and with N
obstacles the unsigned test forbids large parts of the sphere for intruders
that are receding -- which can empty a feasible set that is not actually empty.
The approach test below is signed.
"""

import numpy as np


def cone_half_angle(separation, rpz):
    """`alpha = arcsin(rpz / d)`, the collision cone's half angle. Eq (2.3).

    Returns `pi/2` once the intruder is inside the protected zone, where the
    cone degenerates to the whole half space and no velocity is safe.
    """
    if separation <= rpz:
        return np.pi / 2

    return float(np.arcsin(rpz / separation))


def buffered_velocity(v_int, direction, buffer_rate, delta_t):
    """Inflate the intruder velocity along the line of sight (D6).

    The buffer is absent from the thesis text and from Table 3.2 but present in
    the flown code, and `CLAUDE.md` records `buffer_rate` as a real free
    parameter that changes the answer. It is kept here, exposed, and defaults
    to zero so a run without it is the honest default rather than a hidden one.
    """
    return np.asarray(v_int, dtype=float) + buffer_rate * delta_t * np.asarray(direction, dtype=float)


class Obstacle:
    """One intruder's velocity obstacle, in the ownship's local frame."""

    def __init__(self, position, velocity, rpz, buffer_rate=0.0, delta_t=0.1):
        self.relative_position = np.asarray(position, dtype=float)
        self.separation = float(np.linalg.norm(self.relative_position))
        self.rpz = float(rpz)

        # Unit line of sight; undefined only if the two are coincident, which
        # the caller must have already rejected as a collision.
        self.direction = (self.relative_position / self.separation
                          if self.separation > 0.0 else np.zeros(3))
        self.alpha = cone_half_angle(self.separation, rpz)
        self.velocity = buffered_velocity(velocity, self.direction,
                                          buffer_rate, delta_t)

    def contains(self, v_own):
        """Is this ownship velocity inside the obstacle -- i.e. a future collision?

        Two conditions, both necessary: the relative velocity must point into
        the cone, and it must be *approaching*. A receding relative velocity can
        sit inside the reflected cone and is harmless.
        """
        v_rel = np.asarray(v_own, dtype=float) - self.velocity
        speed = float(np.linalg.norm(v_rel))
        if speed == 0.0:
            # Perfectly matched velocities never close, so never collide.
            return False

        closing = float(v_rel @ self.direction)
        if closing <= 0.0:
            return False

        return closing / speed > np.cos(self.alpha)

    def time_to_closest_approach(self, v_own):
        """When the two are nearest under the current velocities, or None."""
        v_rel = np.asarray(v_own, dtype=float) - self.velocity
        denominator = float(v_rel @ v_rel)
        if denominator == 0.0:
            return None

        t = -float(self.relative_position @ v_rel) / denominator

        return t if t > 0.0 else None


def build(own_position, own_velocity, intruders, rpz, d_sens,
          buffer_rate=0.0, delta_t=0.1, margin=0.0):
    """Obstacles for every intruder inside `d_sens`, nearest first.

    `intruders` is a sequence of `(position, velocity)` in the same frame as
    the ownship. Ordering by separation is not cosmetic: the selection in
    `policy` reports which obstacle bounds the chosen velocity, and the nearest
    is the one a reader expects to see named.

    **`margin` is not decoration.** The minimum-turn velocity lies exactly on
    the cone boundary, so planning against `rpz` alone buys a predicted miss of
    exactly `rpz` and an actual margin of zero -- any discretisation, sensing
    error or later change of geometry puts it inside. Obstacles are therefore
    built against `rpz + margin` while the collision test keeps `rpz`. The
    thesis achieves the same end differently, by overturning: Eq (2.32) averages
    the minimum turn with `pi/2`, which is where its hard 45-degree floor comes
    from. An explicit margin is preferred here because it is a distance, it
    appears directly in the achieved miss, and it does not couple the safety
    margin to the turn geometry.
    """
    own_position = np.asarray(own_position, dtype=float)

    obstacles = []
    for position, velocity in intruders:
        relative = np.asarray(position, dtype=float) - own_position
        if float(np.linalg.norm(relative)) <= d_sens:
            obstacles.append(Obstacle(relative, velocity, rpz + margin,
                                      buffer_rate, delta_t))

    obstacles.sort(key=lambda o: o.separation)

    return obstacles


def any_contains(obstacles, v_own):
    """Is `v_own` inside any obstacle? The feasibility test the policy uses."""
    return any(obstacle.contains(v_own) for obstacle in obstacles)


def blocked_mask(obstacles, velocities):
    """Which of many candidate velocities are inside *some* obstacle.

    The same test as `Obstacle.contains`, evaluated over an `(M, 3)` array at
    once. The policy searches a 4096-point lattice every cycle against every
    obstacle, so doing it one Python call at a time dominates the run time --
    vectorising it is what makes the density sweeps in the paper affordable.
    """
    velocities = np.asarray(velocities, dtype=float)
    blocked = np.zeros(len(velocities), dtype=bool)

    for obstacle in obstacles:
        v_rel = velocities - obstacle.velocity
        speed = np.linalg.norm(v_rel, axis=1)
        closing = v_rel @ obstacle.direction
        with np.errstate(invalid="ignore", divide="ignore"):
            inside = (speed > 0.0) & (closing > 0.0) & (
                closing / np.where(speed > 0.0, speed, 1.0) > np.cos(obstacle.alpha))
        blocked |= inside

    return blocked
