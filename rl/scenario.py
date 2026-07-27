"""The RL problem definition: observation, action, reward, termination.

Thesis Chapter 4. Kept free of PyBullet and gym so it can be tested directly --
in the original these rules were buried inside a 1053-line simulator subclass
alongside commented-out experiments, and could only be exercised by training.
"""

from dataclasses import dataclass, field

import numpy as np

# Action space (Table 4.2): keep straight, 3 degrees left, 3 degrees right.
STRAIGHT, LEFT, RIGHT = 0, 1, 2
N_ACTIONS = 3
TURN_STEP = np.radians(3.0)

# Observation bounds, in the order of Eq (4.2). Kept here rather than in `env`
# so they can be checked without gym installed.
OBS_LOW = np.array([-40, -40, -40, -20, -20, -20, -10, -40, -40, -40],
                   dtype=np.float32)
OBS_HIGH = np.array([40, 40, 40, 20, 20, 20, 40, 40, 40, 40], dtype=np.float32)

# Episode outcomes.
COLLISION = "collision"
GROUND = "ground"
GOAL = "goal"
OUTSIDE = "outside"
TIMEOUT = "timeout"


@dataclass
class ScenarioConfig:
    """Section 4.2. Defaults are the first trained agent (intruder in z = 6 m)."""

    ownship_start: np.ndarray = field(
        default_factory=lambda: np.array([-10.0, 0.0, 6.0]))
    goal: np.ndarray = field(default_factory=lambda: np.array([9.0, 0.0, 6.0]))
    collision_point: np.ndarray = field(
        default_factory=lambda: np.array([0.0, 0.0, 6.0]))

    protected_radius: float = 1.0
    ownship_speed: float = 0.5
    time_to_collision: float = 20.0
    episode_seconds: float = 50.0

    # Intruder spawn box. The second agent lifts z off the plane (Section 4.4).
    intruder_x: tuple = (8.0, 15.0)
    intruder_y: tuple = (-9.0, 9.0)
    intruder_z: tuple = (6.0, 6.0)

    # Divergence D11: this fifth criterion is in the code but not in the
    # thesis's list of four termination conditions.
    domain_radius: float = 40.0

    # Divergence D13: the thesis states Eq (4.4), a 0.01 m/s gate on the
    # velocity error. The code that trained the agents gated on the *angle*
    # between current and target velocity, in DEGREES, at the same 0.01.
    settle_tolerance_deg: float = 0.01

    @classmethod
    def second_agent(cls):
        """Section 4.4: the intruder is no longer confined to the goal plane."""
        return cls(intruder_z=(1.0, 15.0))


def sample_intruder_start(config, rng):
    """Uniform spawn in the configured box (Section 4.2)."""
    return np.array([rng.uniform(*config.intruder_x),
                     rng.uniform(*config.intruder_y),
                     rng.uniform(*config.intruder_z)])


def intruder_velocity(config, start):
    """Constant velocity carrying the intruder to the conflict on schedule."""
    return (config.collision_point - np.asarray(start)) / config.time_to_collision


def observation(own_pos, own_vel, int_pos, int_vel, goal, protected_radius):
    """Eq (4.2): [x_o - x_i, v_o - v_i, d_oi - r_pz, x_o - x_g], 10 numbers.

    Chosen to mirror the inputs I-3DVO needs to compute a turn angle, so the
    agent sees the same information the geometric law does.
    """
    own_pos = np.asarray(own_pos, dtype=float)
    int_pos = np.asarray(int_pos, dtype=float)
    rel_pos = own_pos - int_pos

    return np.hstack([rel_pos,
                      np.asarray(own_vel, dtype=float) - np.asarray(int_vel, dtype=float),
                      np.linalg.norm(rel_pos) - protected_radius,
                      own_pos - np.asarray(goal, dtype=float)]).astype(np.float32)


def turn_matrix(action):
    """Rotate the target velocity about the vertical axis. Eq (4.3).

    Yaw-only, so the maneuver reads like a fixed-wing turn and does not use the
    quadrotor's omnidirectional capability -- Section 4.2.3 acknowledges this.
    """
    if action == STRAIGHT:
        angle = 0.0
    elif action == LEFT:
        angle = TURN_STEP
    elif action == RIGHT:
        angle = -TURN_STEP
    else:
        raise ValueError(f"action must be 0, 1 or 2; got {action!r}")

    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0.0],
                     [s, c, 0.0],
                     [0.0, 0.0, 1.0]])


def heading_error_deg(current_vel, target_vel):
    """Angle between current and commanded velocity, in degrees."""
    cur = np.asarray(current_vel, dtype=float)
    tgt = np.asarray(target_vel, dtype=float)

    n_cur, n_tgt = np.linalg.norm(cur), np.linalg.norm(tgt)
    if n_cur == 0.0 or n_tgt == 0.0:
        return 0.0

    cos = np.clip(np.dot(cur, tgt) / (n_cur * n_tgt), -1.0, 1.0)
    return float(np.degrees(np.arccos(cos)))


def may_act(current_vel, target_vel, config):
    """Section 4.2.3: don't issue a new target until the last one is reached,
    or the ownship chases a set-point it never attains."""
    return heading_error_deg(current_vel, target_vel) < config.settle_tolerance_deg


def reward(own_pos, previous_own_pos, config):
    """Eq (4.5): progress toward the goal, plus 10 for arriving.

    No collision penalty -- Section 4.2.4 drops it following [36], which found
    that `b_col` raises training variance enough to impede learning. That choice
    is load-bearing: collisions are discouraged only because they end the episode
    early and cut off future reward.
    """
    own_pos = np.asarray(own_pos, dtype=float)
    goal = config.goal

    progress = (np.linalg.norm(np.asarray(previous_own_pos, dtype=float) - goal)
                - np.linalg.norm(own_pos - goal))
    bonus = 10.0 if np.linalg.norm(own_pos - goal) < config.protected_radius else 0.0

    return float(progress + bonus)


def termination(own_pos, int_pos, elapsed, config):
    """Section 4.2.5's four criteria, plus the undocumented domain check (D11).

    Returns the outcome string, or None if the episode continues.
    """
    own_pos = np.asarray(own_pos, dtype=float)

    if np.linalg.norm(own_pos - np.asarray(int_pos, dtype=float)) < config.protected_radius:
        return COLLISION
    if own_pos[2] < 0.1:
        return GROUND
    if np.linalg.norm(own_pos - config.goal) > config.domain_radius:
        return OUTSIDE
    if np.linalg.norm(own_pos - config.goal) < config.protected_radius:
        return GOAL
    if elapsed > config.episode_seconds:
        return TIMEOUT

    return None
