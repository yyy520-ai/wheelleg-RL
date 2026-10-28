"""Check imports, continuous MuJoCo physics, and offscreen rendering."""

import json
import platform
from importlib.metadata import version
from pathlib import Path

import gymnasium as gym
import numpy as np
import onnx
import onnxruntime as ort
import torch
from PIL import Image
from stable_baselines3.common.env_checker import check_env


def main():
    output = Path(__file__).resolve().parent / "outputs" / "checks"
    output.mkdir(parents=True, exist_ok=True)
    torch.set_num_threads(1)
    report = {
        "python": platform.python_version(),
        "platform": platform.platform(),
        "packages": {
            name: version(name)
            for name in (
                "torch", "mujoco", "gymnasium", "stable-baselines3",
                "tensorboard", "onnx", "onnxruntime",
            )
        },
        "torch_cuda_available": torch.cuda.is_available(),
        "training_device": "cpu",
    }
    identity = onnx.helper.make_model(
        onnx.helper.make_graph(
            [onnx.helper.make_node("Identity", ["x"], ["y"])],
            "runtime-check",
            [onnx.helper.make_tensor_value_info("x", onnx.TensorProto.FLOAT, [1, 4])],
            [onnx.helper.make_tensor_value_info("y", onnx.TensorProto.FLOAT, [1, 4])],
        ),
        opset_imports=[onnx.helper.make_opsetid("", 13)],
        ir_version=10,
    )
    onnx.checker.check_model(identity)
    session = ort.InferenceSession(identity.SerializeToString(), providers=["CPUExecutionProvider"])
    sample = np.array([[1, 2, 3, 4]], dtype=np.float32)
    np.testing.assert_array_equal(session.run(None, {"x": sample})[0], sample)
    report["onnx_runtime_cpu"] = "passed"
    for name in ("CartPole-v1", "InvertedPendulum-v5"):
        env = gym.make(name)
        check_env(env.unwrapped)
        obs, _ = env.reset(seed=0)
        env.action_space.seed(0)
        for _ in range(100):
            obs, reward, terminated, truncated, _ = env.step(env.action_space.sample())
            assert np.isfinite(obs).all() and np.isfinite(reward)
            if terminated or truncated:
                obs, _ = env.reset()
        report[name] = {
            "observation_shape": list(env.observation_space.shape),
            "action_space": str(env.action_space),
            "physics": "passed",
        }
        env.close()

    env = gym.make("InvertedPendulum-v5", render_mode="rgb_array", width=640, height=480)
    env.reset(seed=0)
    frame = env.render()
    assert frame.shape == (480, 640, 3), frame.shape
    Image.fromarray(frame).save(output / "mujoco-preview.png")
    env.close()
    report["offscreen_rendering"] = "passed"
    (output / "environment-report.json").write_text(
        json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8"
    )
    print(json.dumps(report, indent=2, ensure_ascii=False))
    print("Environment checks passed.")


if __name__ == "__main__":
    main()
