"""Watch the latest saved wheel-leg PPO policy, without sending hardware commands."""
import argparse
from pathlib import Path

import torch
from stable_baselines3 import PPO

from .env import PROJECT, WheelLegBalanceEnv


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--run", type=Path)
    p.add_argument("--episodes", type=int, default=3)
    p.add_argument("--seed", type=int, default=10000)
    args = p.parse_args()
    pointer = PROJECT/"outputs"/"wheelleg-ppo"/"recommended-run.txt"
    if not pointer.exists():
        pointer = pointer.with_name("latest-run.txt")
    run = args.run or Path(pointer.read_text(encoding="utf-8").strip())
    torch.set_num_threads(1)
    policy = PPO.load(run/"best_model", device="cpu")
    env = WheelLegBalanceEnv(model_path=run/"model"/"robot.xml", spec_path=run/"policy_spec.json", render_mode="human")
    print(f"Simulation only: {run}\nClose the window or press Ctrl+C to stop.")
    try:
        for i in range(args.episodes):
            obs, _ = env.reset(seed=args.seed+i)
            while True:
                if env.viewer is not None and not env.viewer.is_running():
                    return
                action, _ = policy.predict(obs, deterministic=True)
                obs, _, term, trunc, info = env.step(action)
                if term or trunc:
                    print(f"Episode {i+1}: {info['elapsed_seconds']:.2f}s, {info['reason']}, drift {info['drift_m']:.3f}m")
                    break
    except KeyboardInterrupt:
        pass
    finally:
        env.close()


if __name__ == "__main__":
    main()
