"""Train the collision-avoidance agent with DQN (thesis Section 4.2.1, 4.3.1).

    python3 -m rl.train --steps 5000000 --agent second --out runs/agent2

Hyperparameters are the SB3 defaults except `exploration_fraction`, which the
thesis raised from 0.1 to 0.4 (Table 4.1). Network: 4 hidden layers of 256.

Unlike the original run, checkpoints are saved periodically. Both trained agents
in the thesis were taken at 5M steps while the *best* agent was at 2.5M (first)
and 3.5M (second), and those weights are unrecoverable -- Section 4.3.1 blames
catastrophic forgetting and recommends exactly this fix.
"""

import argparse

from stable_baselines3 import DQN
from stable_baselines3.common.callbacks import CheckpointCallback

from .env import CollisionAvoidanceAviary
from .scenario import ScenarioConfig

HYPERPARAMETERS = dict(
    learning_rate=1e-4,
    buffer_size=1_000_000,
    learning_starts=50_000,
    batch_size=32,
    tau=1.0,
    gamma=0.99,
    exploration_fraction=0.4,
)

POLICY_KWARGS = dict(net_arch=[256, 256, 256, 256])


def parse_args():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--steps", type=int, default=5_000_000)
    p.add_argument("--agent", choices=("first", "second"), default="first",
                   help="'second' lifts the intruder off the goal plane")
    p.add_argument("--out", default="runs/agent")
    p.add_argument("--checkpoint-every", type=int, default=250_000)
    p.add_argument("--seed", type=int, default=None)
    p.add_argument("--gui", action="store_true")
    return p.parse_args()


def main():
    args = parse_args()
    config = (ScenarioConfig.second_agent() if args.agent == "second"
              else ScenarioConfig())

    env = CollisionAvoidanceAviary(config=config, gui=args.gui)
    model = DQN("MlpPolicy", env, policy_kwargs=POLICY_KWARGS, verbose=1,
                seed=args.seed, tensorboard_log=f"{args.out}/tb",
                **HYPERPARAMETERS)

    model.learn(total_timesteps=args.steps,
                callback=CheckpointCallback(save_freq=args.checkpoint_every,
                                            save_path=f"{args.out}/checkpoints",
                                            name_prefix="dqn"))
    model.save(f"{args.out}/final")
    env.close()
    print(f"Saved to {args.out}/final")


if __name__ == "__main__":
    main()
