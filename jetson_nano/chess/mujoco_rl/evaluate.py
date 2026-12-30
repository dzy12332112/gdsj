"""Evaluate a trained policy and report score, collision and fixed-speed stats."""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np

try:
    from .env import ChessMuJoCoEnv
except ImportError:  # direct ``python evaluate.py`` execution
    from env import ChessMuJoCoEnv


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("model", type=Path)
    parser.add_argument("--team", choices=("red", "white"), default="red")
    parser.add_argument("--episodes", type=int, default=20)
    parser.add_argument("--speed", type=float, default=0.40)
    parser.add_argument("--seconds", type=float, default=60.0)
    parser.add_argument("--seed", type=int, default=1000)
    args = parser.parse_args()
    try:
        from stable_baselines3 import PPO
    except ImportError as exc:
        raise SystemExit("Install requirements-mujoco-rl.txt before evaluation.") from exc
    env = ChessMuJoCoEnv(team=args.team, speed=args.speed, seconds=args.seconds, seed=args.seed)
    model = PPO.load(str(args.model), env=env)
    rows = []
    for episode in range(args.episodes):
        obs, _ = env.reset(seed=args.seed + episode)
        speeds = []
        while True:
            action, _ = model.predict(obs, deterministic=True)
            obs, _, terminated, truncated, info = env.step(action)
            speeds.append(info["speed"])
            if terminated or truncated:
                rows.append((info["score"], info["rival_score"], info["collisions"], np.mean(speeds)))
                break
    data = np.asarray(rows, dtype=float)
    print("episodes", len(rows))
    print("score mean/std", data[:, 0].mean(), data[:, 0].std())
    print("rival score mean", data[:, 1].mean())
    print("collisions mean", data[:, 2].mean())
    print("speed mean/std", data[:, 3].mean(), data[:, 3].std())
    env.close()


if __name__ == "__main__":
    main()
