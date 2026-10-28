"""PPO demonstrations; these environments are not the team's wheel-legged robot."""

import argparse
import json
from pathlib import Path

import gymnasium as gym
import numpy as np
import torch
from PIL import Image
from stable_baselines3 import PPO
from stable_baselines3.common.evaluation import evaluate_policy
from stable_baselines3.common.monitor import Monitor

ROOT = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--env", choices=["CartPole-v1", "InvertedPendulum-v5"],
                        default="InvertedPendulum-v5")
    parser.add_argument("--steps", type=int, default=50_000)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--watch", action="store_true", help="Watch a saved policy; close with Ctrl+C")
    args = parser.parse_args()
    if args.steps <= 0:
        parser.error("--steps must be positive")
    torch.set_num_threads(1)
    output = ROOT / "outputs" / args.env / f"seed-{args.seed}"
    output.mkdir(parents=True, exist_ok=True)
    model_path = output / "ppo"

    if args.watch:
        model = PPO.load(model_path, device="cpu")
        env = gym.make(args.env, render_mode="human")
        obs, _ = env.reset(seed=args.seed)
        try:
            while True:
                action, _ = model.predict(obs, deterministic=True)
                obs, _, terminated, truncated, _ = env.step(action)
                if terminated or truncated:
                    obs, _ = env.reset()
        except KeyboardInterrupt:
            pass
        finally:
            env.close()
        return

    env = Monitor(gym.make(args.env), str(output / "train.monitor.csv"))
    model = PPO(
        "MlpPolicy", env, device="cpu", seed=args.seed,
        n_steps=1024, batch_size=64, verbose=1,
        policy_kwargs={"net_arch": {"pi": [64, 64], "vf": [64, 64]}},
        tensorboard_log=str(ROOT / "logs" / args.env),
    )
    model.learn(total_timesteps=args.steps)
    model.save(model_path)
    actual_steps = model.num_timesteps
    env.close()

    # Evaluate the loaded checkpoint, not only the model still in memory.
    loaded = PPO.load(model_path, device="cpu")
    eval_env = Monitor(gym.make(args.env))
    eval_env.reset(seed=args.seed + 10_000)
    episode_returns, episode_lengths = evaluate_policy(
        loaded, eval_env, n_eval_episodes=10, deterministic=True,
        return_episode_rewards=True,
    )
    eval_env.close()
    result = {
        "environment": args.env,
        "seed": args.seed,
        "requested_training_steps": args.steps,
        "actual_training_steps": actual_steps,
        "device": "cpu",
        "loaded_checkpoint_evaluated": True,
        "evaluation_episodes": 10,
        "mean_return": float(np.mean(episode_returns)),
        "std_return": float(np.std(episode_returns)),
        "episode_returns": [float(x) for x in episode_returns],
        "episode_lengths": [int(x) for x in episode_lengths],
    }
    (output / "evaluation.json").write_text(
        json.dumps(result, indent=2), encoding="utf-8"
    )

    if args.env == "InvertedPendulum-v5":
        preview = gym.make(args.env, render_mode="rgb_array", width=640, height=480)
        obs, _ = preview.reset(seed=123)
        for _ in range(100):
            action, _ = loaded.predict(obs, deterministic=True)
            obs, _, terminated, truncated, _ = preview.step(action)
            if terminated or truncated:
                obs, _ = preview.reset()
        Image.fromarray(preview.render()).save(output / "trained-preview.png")
        preview.close()
    print(json.dumps(result, indent=2))
    print(f"Checkpoint: {model_path}.zip")


if __name__ == "__main__":
    main()
