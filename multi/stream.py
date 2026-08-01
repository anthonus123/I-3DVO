"""Intruders that appear over time, each on a collision course when it appears.

The obvious multi-intruder scenario -- take the thesis's construction and draw
N intruders instead of one -- does not pose a multi-intruder problem, and it is
worth saying why, because the mistake is easy to make and it flatters the
result.

In the thesis's setup the intruder is aimed at a fixed **collision point**: the
place the ownship will be if it does not manoeuvre. With N intruders aimed at
that same point, one small turn moves the ownship off the point and every
intruder misses at once. Measured 2026-07-31 by `experiments.experiment_fixed_point`,
200 runs per point at `d_sens = 10 m` with arrivals staggered: the median turn
required is 19.5 degrees at N = 1 and 21.0 degrees at N = 24, with no collisions
and no infeasible cycles at any N. The difficulty is **flat in N** -- adding
twenty-three aircraft costs one and a half degrees of turn. Staggering the
arrival times does not fix it, because later intruders are aimed at a track the
ownship has already left.

A genuine multi-intruder conflict needs each intruder to be on a collision
course **with the ownship as it is actually flying at the moment it appears**.
That is not adversarial: it is what non-cooperative traffic converging on a
vehicle looks like. Each intruder is launched from the sensing boundary with
the constant velocity that closes on the ownship's current state, and thereafter
it never reacts -- exactly the point-mass intruder of Chapter 3.

The consequence is the property that makes the problem hard: evading intruder
`j` changes the ownship's velocity, so intruder `j+1`, which was launched
against the *new* velocity, constrains a different part of the sphere. The
feasible set has to be recomputed, which is why continuous re-planning is a
requirement of the method rather than a refinement of it.
"""

from dataclasses import dataclass, field

import numpy as np


@dataclass
class Stream:
    """A schedule of intruders to launch at the ownship as it flies."""

    spawn_times: np.ndarray            # when each intruder appears [s]
    bearings: np.ndarray               # (N, 2) unit-sphere samples for the launch direction
    closing_speeds: np.ndarray         # each intruder's speed [m/s]
    spawn_range: float = 12.0          # launched from this far out [m]
    x_own: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 0.0]))
    v_own: np.ndarray = field(default_factory=lambda: np.array([1.0, 0.0, 0.0]))
    t_final: float = 40.0
    t_step: float = 0.05

    @property
    def count(self):
        return len(self.spawn_times)


def sample_stream(rng, count=4, t_final=40.0, spawn_range=12.0,
                  speed_range=(0.8, 1.6), forward_cone_deg=75.0,
                  v_own=(1.0, 0.0, 0.0)):
    """A stream of `count` intruders spread over the run.

    `forward_cone_deg` keeps the launch bearing in front of the ownship. An
    intruder appearing behind and slower than the ownship can never reach it, so
    without the restriction most of the sample would be no conflict at all.
    """
    spawn_times = np.sort(rng.uniform(1.0, t_final - 12.0, size=count))

    # Bearings as (cos polar, azimuth) so the polar angle is uniform in solid
    # angle within the forward cone rather than clustered at its axis.
    cos_max = np.cos(np.radians(forward_cone_deg))
    bearings = np.column_stack((rng.uniform(cos_max, 1.0, size=count),
                                rng.uniform(0.0, 2.0 * np.pi, size=count)))

    return Stream(spawn_times=spawn_times, bearings=bearings,
                  closing_speeds=rng.uniform(*speed_range, size=count),
                  spawn_range=spawn_range, v_own=np.asarray(v_own, dtype=float),
                  t_final=t_final)


def launch(stream, index, x_own, v_own):
    """Position and velocity for one intruder, on a collision course now.

    The intruder is placed `spawn_range` away on the sampled bearing, measured
    from the ownship's current heading, and given the constant velocity that
    brings it to the ownship's position at the time the ownship would arrive
    there under its current velocity. Solving that is the same intercept
    problem `aas.encounter.intercept_time` states, taken from the other side.
    """
    cos_polar, azimuth = stream.bearings[index]
    speed = float(stream.closing_speeds[index])

    # An orthonormal frame with `forward` along the ownship's heading.
    forward = v_own / np.linalg.norm(v_own)
    reference = np.array([0.0, 0.0, 1.0])
    if abs(float(forward @ reference)) > 0.9:
        reference = np.array([0.0, 1.0, 0.0])
    right = np.cross(forward, reference)
    right /= np.linalg.norm(right)
    up = np.cross(right, forward)

    sin_polar = np.sqrt(max(0.0, 1.0 - cos_polar ** 2))
    bearing = (cos_polar * forward
               + sin_polar * np.cos(azimuth) * right
               + sin_polar * np.sin(azimuth) * up)

    position = x_own + stream.spawn_range * bearing

    # Collision course: |x_own + v_own t - position| = speed * t. Smallest
    # positive root of the standard intercept quadratic.
    delta = x_own - position
    a = float(v_own @ v_own) - speed ** 2
    b = 2.0 * float(delta @ v_own)
    c = float(delta @ delta)

    if abs(a) < 1e-9:
        t = -c / b if abs(b) > 1e-12 else None
    else:
        discriminant = b * b - 4.0 * a * c
        if discriminant < 0.0:
            t = None
        else:
            roots = [r for r in ((-b - np.sqrt(discriminant)) / (2.0 * a),
                                 (-b + np.sqrt(discriminant)) / (2.0 * a))
                     if r > 0.0]
            t = min(roots) if roots else None

    if t is None or t <= 0.0:
        return None

    aim = x_own + v_own * t

    return position, (aim - position) / t
