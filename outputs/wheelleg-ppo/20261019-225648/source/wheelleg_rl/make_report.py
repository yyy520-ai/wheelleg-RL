"""Produce a compact training plot and a policy rollout preview from saved results."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image
import torch
from stable_baselines3 import PPO

from .env import WheelLegBalanceEnv


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    run = args.run
    history = json.loads((run/"training-history.json").read_text(encoding="utf-8"))
    fig, axes = plt.subplots(1, 2, figsize=(10, 3.6), constrained_layout=True)
    steps = [x["timesteps"] for x in history]
    axes[0].plot(steps, [x["mean_survival_seconds"] for x in history], marker="o", color="#126891")
    axes[0].set(xlabel="Policy steps", ylabel="Mean survival (s)", ylim=(0, 10.5), title="Validation: 8 fixed-seed episodes")
    axes[1].plot(steps, [x["qualified_balance_rate"]*100 for x in history], marker="o", color="#126891")
    axes[1].set(xlabel="Policy steps", ylabel="Qualified balance (%)", ylim=(-5, 105), title="10 s, pitch <5 deg, drift <0.3 m, yaw <15 deg")
    for ax in axes:
        ax.grid(alpha=.2)
        ax.ticklabel_format(axis="x", style="sci", scilimits=(0, 0))
    fig.savefig(run/"training-curve.png", dpi=160)
    plt.close(fig)
    torch.set_num_threads(1)
    policy = PPO.load(run/"best_model", device="cpu")
    env = WheelLegBalanceEnv(model_path=run/"model"/"robot.xml", spec_path=run/"policy_spec.json", render_mode="rgb_array")
    obs, _ = env.reset(seed=10001)
    frames = [Image.fromarray(env.render()).resize((480,360))]
    info = None
    for k in range(1000):
        action, _ = policy.predict(obs, deterministic=True)
        obs, _, term, trunc, info = env.step(action)
        if k % 5 == 0:
            frames.append(Image.fromarray(env.render()).resize((480,360)))
        if term or trunc:
            break
    frames[0].save(run/"policy-preview.gif", save_all=True, append_images=frames[1:], duration=50, loop=0)
    Image.fromarray(env.render()).save(run/"trained-standing.png")
    env.close()
    print(json.dumps({"preview_seed":10001, "final_info":info}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
