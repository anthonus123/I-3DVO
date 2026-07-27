"""Score a trained agent on the metrics the thesis reports (Section 4.3.2).

    python3 -m rl.evaluate --model runs/agent/final --episodes 500

Reports resolved-collision ratio, goal-attainment ratio and mean minimum
clearance -- the numbers to compare against 83.8% / 72.9% / 1.44 m (agent 1) and
89.6% / 0% / 3.47 m (agent 2). The original evaluated by wall-clock time
("six hours"), which is not reproducible; this counts episodes.
"""

import argparse
import json

import numpy as np
from stable_baselines3 import DQN

from .env import CollisionAvoidanceAviary
from .scenario import COLLISION, GOAL, ScenarioConfig


def parse_args():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--model", required=True)
    p.add_argument("--episodes", type=int, default=500)
    p.add_argument("--agent", choices=("first", "second"), default="first")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--gui", action="store_true")
    p.add_argument("--out", default=None, help="write metrics as JSON")
    return p.parse_args()


def run_episode(model, env):
    """Play one episode. Returns (outcome, min clearance, min goal distance)."""
    obs = env.reset()
    done = False
    min_doi, min_dgoal = np.inf, np.inf

    while not done:
        action, _ = model.predict(obs, deterministic=True)
        obs, _, done, info = env.step(int(action))
        min_doi = min(min_doi, info["d_oi"])
        min_dgoal = min(min_dgoal, info["d_goal"])

    return env.outcome, min_doi, min_dgoal


def main():
    args = parse_args()
    config = (ScenarioConfig.second_agent() if args.agent == "second"
              else ScenarioConfig())

    env = CollisionAvoidanceAviary(config=config,
                                   rng=np.random.default_rng(args.seed),
                                   gui=args.gui)
    model = DQN.load(args.model)

    outcomes, clearances, goal_distances = [], [], []
    for i in range(args.episodes):
        outcome, min_doi, min_dgoal = run_episode(model, env)
        outcomes.append(outcome)
        clearances.append(min_doi)
        goal_distances.append(min_dgoal)
        if (i + 1) % 25 == 0:
            print(f"{i + 1}/{args.episodes} episodes")
    env.close()

    n = len(outcomes)
    collisions = outcomes.count(COLLISION)
    goals = outcomes.count(GOAL)
    metrics = {
        "episodes": n,
        "collisions": collisions,
        "resolved_collision_ratio": (n - collisions) / n,
        "goal_attainment_ratio": goals / n,
        "goal_attainment_excluding_collisions": (
            goals / (n - collisions) if n > collisions else 0.0),
        "mean_min_clearance": float(np.mean(clearances)),
        "mean_min_goal_distance": float(np.mean(goal_distances)),
    }

    print(json.dumps(metrics, indent=2))
    if args.out:
        with open(args.out, "w") as fh:
            json.dump(metrics, fh, indent=2)


if __name__ == "__main__":
    main()
