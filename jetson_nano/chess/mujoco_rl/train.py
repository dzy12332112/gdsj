"""Train a fixed-speed PPO policy in the MuJoCo chess environment."""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np

try:
    from .env import ChessMuJoCoEnv
except ImportError:  # direct ``python train.py`` execution
    from env import ChessMuJoCoEnv


def _evaluate_one(model, env, seed: int) -> tuple[float, int, int, float]:
    observation, _ = env.reset(seed=seed)
    speeds = []
    total_reward = 0.0
    while True:
        action, _ = model.predict(observation, deterministic=True)
        observation, reward, terminated, truncated, info = env.step(action)
        total_reward += float(reward)
        speeds.append(float(info["speed"]))
        if terminated or truncated:
            return (float(info["score"]), int(info["collisions"]),
                    int(info["rival_score"]), float(np.mean(speeds)))


def _make_report_callback(report_every: int, seconds: float, speed: float, seed: int):
    from stable_baselines3.common.callbacks import BaseCallback

    class LiveReportCallback(BaseCallback):
        def __init__(self):
            super().__init__(verbose=0)
            self.next_report = report_every
            self.red = ChessMuJoCoEnv(team="red", speed=speed, seconds=seconds,
                                      seed=seed + 101)
            self.white = ChessMuJoCoEnv(team="white", speed=speed, seconds=seconds,
                                        seed=seed + 202)

        def _on_step(self) -> bool:
            if self.num_timesteps < self.next_report:
                return True
            red = _evaluate_one(self.model, self.red, seed + self.num_timesteps + 1)
            white = _evaluate_one(self.model, self.white, seed + self.num_timesteps + 2)
            print(
                "[live] train_steps=%d | red score=%d collisions=%d speed=%.3f m/s "
                "| white score=%d collisions=%d speed=%.3f m/s" % (
                    self.num_timesteps, red[0], red[1], red[3],
                    white[0], white[1], white[3]),
                flush=True,
            )
            self.next_report += report_every
            return True

        def _on_training_end(self) -> None:
            self.red.close()
            self.white.close()

    return LiveReportCallback()


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--team", choices=("red", "white", "both"), default="both")
    parser.add_argument("--speed", type=float, default=0.40,
                        help="fixed nominal speed in m/s")
    parser.add_argument("--seconds", type=float, default=60.0)
    parser.add_argument("--steps", type=int, default=500_000,
                        help="PPO environment steps")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--out", type=Path, default=Path("mujoco_rl/models"))
    parser.add_argument("--no-domain-randomization", action="store_true")
    parser.add_argument("--report-every", type=int, default=10_000)
    args = parser.parse_args()

    try:
        from stable_baselines3 import PPO
        from stable_baselines3.common.callbacks import CallbackList, CheckpointCallback
        from stable_baselines3.common.env_checker import check_env
    except ImportError as exc:
        raise SystemExit(
            "Install requirements-mujoco-rl.txt before training."
        ) from exc

    # The policy is a small MLP. On Windows, PyTorch's default thread pool
    # spends more time scheduling than computing for this workload.
    import torch
    torch.set_num_threads(1)
    torch.set_num_interop_threads(1)

    env = ChessMuJoCoEnv(
        team="random" if args.team == "both" else args.team,
        speed=args.speed,
        seconds=args.seconds,
        seed=args.seed,
        domain_randomization=not args.no_domain_randomization,
    )
    check_env(env, warn=True)
    args.out.mkdir(parents=True, exist_ok=True)
    model = PPO(
        "MlpPolicy",
        env,
        seed=args.seed,
        verbose=1,
        n_steps=1024,
        batch_size=256,
        learning_rate=3e-4,
        gamma=0.995,
        gae_lambda=0.95,
        ent_coef=0.01,
        tensorboard_log=str(args.out / "tensorboard"),
    )
    callback = CallbackList([
        _make_report_callback(args.report_every, args.seconds, args.speed, args.seed),
        CheckpointCallback(
            save_freq=max(1, args.report_every),
            save_path=str(args.out / "checkpoints"),
            name_prefix=f"ppo_{args.team}_speed_{args.speed:.2f}",
            save_replay_buffer=False,
        ),
    ])
    model.learn(total_timesteps=args.steps, progress_bar=True, callback=callback)
    path = args.out / f"ppo_{args.team}_speed_{args.speed:.2f}"
    model.save(str(path))
    env.close()
    print(f"saved {path}.zip")


if __name__ == "__main__":
    main()
