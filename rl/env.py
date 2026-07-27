"""Gym environment: ownship reaches a goal while avoiding a neutral intruder.

Thesis Chapter 4. This is thin glue -- the physics come from
`gym-pybullet-drones` upstream and the rules from `rl/scenario.py`. The original
carried a 1053-line modified copy of `VelocityAviary`; almost all of it was
upstream boilerplate and commented-out experiments.

Requires `gym-pybullet-drones` and its dependencies:  pip install -e ".[rl]"
"""

import numpy as np
from gym import spaces
from gym_pybullet_drones.envs.VelocityAviary import VelocityAviary

from . import scenario as sc

OWNSHIP, INTRUDER = 0, 1


class CollisionAvoidanceAviary(VelocityAviary):
    """Two drones: the learning ownship and a constant-velocity intruder."""

    def __init__(self, config=None, rng=None, **kwargs):
        self.config = config or sc.ScenarioConfig()
        self.rng = rng or np.random.default_rng()

        intruder_start = sc.sample_intruder_start(self.config, self.rng)
        initial = np.vstack([self.config.ownship_start, intruder_start])

        self._intruder_velocity = sc.intruder_velocity(self.config, intruder_start)
        self._target_vel = self._initial_ownship_velocity()
        self._previous_pos = np.array(self.config.ownship_start, dtype=float)
        self.outcome = None

        super().__init__(num_drones=2, initial_xyzs=initial, **kwargs)

    def _initial_ownship_velocity(self):
        heading = self.config.collision_point - self.config.ownship_start
        return heading / np.linalg.norm(heading) * self.config.ownship_speed

    # -- spaces -----------------------------------------------------------

    def _actionSpace(self):
        return spaces.Discrete(sc.N_ACTIONS)

    def _observationSpace(self):
        return spaces.Box(low=sc.OBS_LOW, high=sc.OBS_HIGH, dtype=np.float32)

    def _computeObs(self):
        return sc.observation(self.pos[OWNSHIP], self.vel[OWNSHIP],
                              self.pos[INTRUDER], self.vel[INTRUDER],
                              self.config.goal, self.config.protected_radius)

    # -- stepping ---------------------------------------------------------

    def _preprocessAction(self, action):
        """Turn the discrete action into motor RPMs via the velocity PID.

        The agent only gets to steer once the vehicle has settled onto the
        previous command (Section 4.2.3).
        """
        if sc.may_act(self.vel[OWNSHIP], self._target_vel, self.config):
            self._target_vel = sc.turn_matrix(action) @ self._target_vel

        commanded = np.vstack([self._target_vel, self._intruder_velocity])

        rpm = np.zeros((self.NUM_DRONES, 4))
        for i, target in enumerate(commanded):
            state = self._getDroneStateVector(i)
            speed = np.linalg.norm(target)
            direction = target / speed if speed else np.zeros(3)

            rpm[i, :], _, _ = self.ctrl[i].computeControl(
                control_timestep=self.AGGR_PHY_STEPS * self.TIMESTEP,
                cur_pos=state[0:3], cur_quat=state[3:7],
                cur_vel=state[10:13], cur_ang_vel=state[13:16],
                target_pos=state[0:3],
                target_rpy=np.array([0.0, 0.0, state[9]]),
                target_vel=speed * direction)
        return rpm

    def _computeReward(self, action=None):
        value = sc.reward(self.pos[OWNSHIP], self._previous_pos, self.config)
        self._previous_pos = np.array(self.pos[OWNSHIP], dtype=float)
        return value

    def _computeDone(self):
        self.outcome = sc.termination(self.pos[OWNSHIP], self.pos[INTRUDER],
                                      self.step_counter * self.TIMESTEP,
                                      self.config)
        return self.outcome is not None

    def _computeInfo(self):
        return {"outcome": self.outcome,
                "d_oi": float(np.linalg.norm(self.pos[OWNSHIP] - self.pos[INTRUDER])),
                "d_goal": float(np.linalg.norm(self.pos[OWNSHIP] - self.config.goal))}

    def reset(self):
        """Re-roll the intruder so each episode is a new collision geometry."""
        intruder_start = sc.sample_intruder_start(self.config, self.rng)
        self.INIT_XYZS[INTRUDER] = intruder_start
        self._intruder_velocity = sc.intruder_velocity(self.config, intruder_start)
        self._target_vel = self._initial_ownship_velocity()
        self._previous_pos = np.array(self.config.ownship_start, dtype=float)
        self.outcome = None
        return super().reset()
