"""Check Gymnasium semantics, shared sensor observations, reset and fall termination."""
import json
from pathlib import Path
import time

import numpy as np
from stable_baselines3.common.env_checker import check_env

from .env import WheelLegBalanceEnv


def main():
    env = WheelLegBalanceEnv()
    check_env(env, warn=True)
    a, _ = env.reset(seed=123)
    b, _ = env.reset(seed=123)
    np.testing.assert_array_equal(a, b)
    records = []
    start = time.perf_counter()
    for seed in range(10):
        obs, _ = env.reset(seed=seed)
        frames = 0
        while True:
            obs, reward, terminated, truncated, info = env.step(np.zeros(2, np.float32))
            assert np.isfinite(obs).all() and np.isfinite(reward)
            frames += 1
            if terminated or truncated:
                assert not info["success"], "Zero torque must not exploit body support as success"
                records.append({"seed": seed, "steps": frames, **info})
                break
    assert any(r["reason"] in ("tilt_limit", "nonwheel_ground_contact") for r in records)
    env.reset(seed=1)
    env.data.qpos[2] -= 0.1
    import mujoco
    mujoco.mj_forward(env.model, env.data)
    _, _, term, _, info = env.step(np.zeros(2, np.float32))
    assert term, "A low/colliding chassis must not count as upright success"
    env.close()
    report = {"checks_passed": True, "observation_shape": [18], "action_shape": [2],
              "policy_dt_seconds": 0.01, "zero_torque_mean_survival_seconds": float(np.mean([r["elapsed_seconds"] for r in records])),
              "zero_torque_episodes": records, "check_elapsed_seconds": time.perf_counter()-start}
    out = Path(__file__).resolve().parents[1] / "outputs" / "wheelleg-env-check.json"
    out.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
