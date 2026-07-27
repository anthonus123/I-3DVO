"""Reinforcement-learning approach to collision avoidance (thesis Chapter 4).

`scenario` is dependency-free and holds the problem definition -- observation,
action, reward, termination. `env`, `train` and `evaluate` need
gym-pybullet-drones and stable-baselines3 and are not imported here.
"""

from .scenario import ScenarioConfig, observation, reward, termination

__all__ = ["ScenarioConfig", "observation", "reward", "termination"]
