"""Export the deterministic PPO actor and verify numerical/closed-loop ONNX equivalence."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil

import numpy as np
import onnx
import torch
from stable_baselines3 import PPO

from robot_interface.observation import GYRO_SCHEMAS, gyro_transform_digest, load_spec, observation_size
from robot_interface.policy_runtime import PolicyRuntime
from .env import PROJECT, WheelLegBalanceEnv
from .evaluate import evaluate


class DeterministicActor(torch.nn.Module):
    def __init__(self, policy):
        super().__init__()
        self.policy = policy

    def forward(self, obs):
        return torch.clamp(self.policy._predict(obs, deterministic=True), -1, 1)


class OnnxAgent:
    def __init__(self, runtime):
        self.runtime = runtime

    def predict(self, obs, deterministic=True):
        action, _ = self.runtime.infer(np.asarray(obs, np.float32)[None, :])
        return action[0], None


def document_bundle(run, checkpoint="best_model.zip"):
    run = Path(run).resolve()
    target = run/"deployment"
    n = observation_size(load_spec(run/"policy_spec.json"))
    manifest = {
        "source_run": str(run), "checkpoint": checkpoint,
        "checkpoint_sha256": hashlib.sha256((run/checkpoint).read_bytes()).hexdigest(),
        "onnx_sha256": hashlib.sha256((target/"policy.onnx").read_bytes()).hexdigest(),
        "input_shape": [1, n], "output_shape": [1, 2], "dtype": "float32",
        "policy_hz": 100, "hip_pd_kp": 50, "hip_pd_kd": 0.8,
        "hip_torque_limit_nm": 3.5, "wheel_torque_limit_nm": 2.8,
        "hardware_tested": False,
    }
    (target/"manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    (target/"README.md").write_text("""# 已训练轮足PPO推理包

本包来自本目录记录的最佳仿真策略，尚未在树莓派或实物上验证。

依赖仅为NumPy与ONNX Runtime；树莓派使用ARM64版本，不要复制Windows虚拟环境。
在本目录运行`python infer_sample.py`可读取样例状态并打印力矩请求，不会发送电机指令。

实际状态调用顺序：`load_spec → HeadingTracker()(state) → build_observation(state, spec) → PolicyRuntime.infer(obs)`。
输入float32 [1,18]（V4航向策略为[1,21]，状态需先经过HeadingTracker，每个控制周期开始时reset），输出归一化动作float32 [1,2]；infer同时返回两轮输出轴力矩N·m。
力矩已按±2.8N·m缩放，不能再次乘减速比。M3508/C620电流换算系数仍需实测确认。

训练假设策略100Hz，四关节PD每1ms运行，Kp=50、Kd=0.8、限幅±3.5N·m。
关节/轮子顺序、零点、单位、方向、机身坐标及固定缩放以policy_spec.json和共用观测模块为准。
上一周期力矩应填写下位机回报的当前生效力矩。仿真已建模轮摩擦、轮系惯量和约16 ms控制延迟（见run目录config.json）。

本包未实现串口协议、时间戳新鲜度检查、失联/跌倒保护或下位机电机控制，不能直接连接电机运行。
模型与检查点校验值见manifest.json；仿真ONNX验证结果见上一级onnx-validation.json。
""", encoding="utf-8")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run", type=Path)
    p.add_argument("--checkpoint", default="best_model.zip")
    args = p.parse_args()
    run = args.run.resolve()
    torch.set_num_threads(1)
    model = PPO.load(run/args.checkpoint, device="cpu")
    spec = load_spec(run/"policy_spec.json")
    n = observation_size(spec)
    # Closed-loop check under the same simulated conditions the run was evaluated with.
    config = json.loads((run/"config.json").read_text(encoding="utf-8"))
    friction = config.get("wheel_friction")
    sim = {"wheel_friction": friction["eval"] if isinstance(friction, dict) else "none",
           "wheel_torque_cap_nm": config.get("wheel_torque_cap_nm"),
           "wheel_armature": config.get("wheel_armature_kg_m2"),
           "control_delay": (config.get("control_delay") or {}).get("mode", "none")}
    model.policy.set_training_mode(False)
    actor = DeterministicActor(model.policy).eval()
    target = run/"deployment"
    target.mkdir(exist_ok=True)
    torch.onnx.export(actor, torch.zeros((1,n), dtype=torch.float32), str(target/"policy.onnx"),
                      input_names=["observation"], output_names=["action"], opset_version=17, dynamo=False)
    graph = onnx.load(target/"policy.onnx")
    metadata = {"observation_schema":spec["observation_schema"],
        "action_schema":spec["action_schema"], "purpose":"trained_wheelleg_ppo_simulation_only"}
    if spec["observation_schema"] in GYRO_SCHEMAS:
        metadata["gyro_transform_sha256"] = gyro_transform_digest(spec)
    onnx.helper.set_model_props(graph, metadata)
    onnx.checker.check_model(graph)
    onnx.save(graph, target/"policy.onnx")
    shutil.copy2(run/"policy_spec.json", target/"policy_spec.json")
    # A minimal inference bundle; no MuJoCo or PyTorch required for actual inference.
    (target/"robot_interface").mkdir(exist_ok=True)
    for name in ("__init__.py", "observation.py", "policy_runtime.py"):
        shutil.copy2(PROJECT/"robot_interface"/name, target/"robot_interface"/name)
    shutil.copy2(PROJECT/"robot_interface"/"sample_state.json", target/"sample_state.json")
    runtime = PolicyRuntime(target/"policy.onnx", spec)
    env = WheelLegBalanceEnv(model_path=run/"model"/"robot.xml", spec_path=run/"policy_spec.json", **sim)
    max_error = 0.0
    checked = 0
    for seed in range(10):
        obs, _ = env.reset(seed=30000+seed)
        for _ in range(100):
            pytorch_action, _ = model.predict(obs, deterministic=True)
            onnx_action, _ = runtime.infer(obs[None, :])
            max_error = max(max_error, float(np.max(np.abs(pytorch_action - onnx_action[0]))))
            np.testing.assert_allclose(onnx_action[0], pytorch_action, atol=1e-5, rtol=1e-5)
            checked += 1
            obs, _, term, trunc, _ = env.step(pytorch_action)
            if term or trunc:
                break
    env.close()
    onnx_eval = evaluate(OnnxAgent(runtime), run/"model"/"robot.xml", run/"policy_spec.json", episodes=30, seed=10000, **sim)
    report = {"checkpoint":args.checkpoint, "simulation":sim, "numeric_samples":checked, "max_absolute_action_error":max_error,
              "onnx_validation_passed":True, "closed_loop_evaluation":onnx_eval,
              "hardware_tested":False}
    (run/"onnx-validation.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    (target/"infer_sample.py").write_text('''"""Offline state-to-torque prediction only; no motor commands are sent."""
import json
from pathlib import Path
from robot_interface.observation import HeadingTracker, load_spec, build_observation
from robot_interface.policy_runtime import PolicyRuntime

root = Path(__file__).resolve().parent
spec = load_spec(root / "policy_spec.json")
state = json.loads((root / "sample_state.json").read_text(encoding="utf-8"))
policy = PolicyRuntime(root / "policy.onnx", spec)
action, torque = policy.infer(build_observation(HeadingTracker()(state), spec))
print(json.dumps({"normalized_action":action.tolist(), "wheel_torque_request_nm":torque.tolist(),
                  "motor_commands_sent":False}, ensure_ascii=False, indent=2))
''', encoding="utf-8")
    document_bundle(run, args.checkpoint)
    print(json.dumps({"deployment_bundle":str(target), "numeric_samples":checked,
                      "max_absolute_action_error":max_error,
                      **{k:v for k,v in onnx_eval.items() if k != "trials"}}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
