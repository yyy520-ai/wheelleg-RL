"""Export the deterministic PPO actor and verify numerical/closed-loop ONNX equivalence."""
import argparse
import json
from pathlib import Path
import shutil

import numpy as np
import onnx
import torch
from stable_baselines3 import PPO

from robot_interface.observation import load_spec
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


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run", type=Path)
    args = p.parse_args()
    run = args.run.resolve()
    torch.set_num_threads(1)
    model = PPO.load(run/"best_model", device="cpu")
    model.policy.set_training_mode(False)
    actor = DeterministicActor(model.policy).eval()
    target = run/"deployment"
    target.mkdir(exist_ok=True)
    torch.onnx.export(actor, torch.zeros((1,18), dtype=torch.float32), str(target/"policy.onnx"),
                      input_names=["observation"], output_names=["action"], opset_version=17, dynamo=False)
    graph = onnx.load(target/"policy.onnx")
    spec = load_spec(run/"policy_spec.json")
    onnx.helper.set_model_props(graph, {"observation_schema":spec["observation_schema"],
        "action_schema":spec["action_schema"], "purpose":"trained_wheelleg_ppo_simulation_only"})
    onnx.checker.check_model(graph)
    onnx.save(graph, target/"policy.onnx")
    shutil.copy2(run/"policy_spec.json", target/"policy_spec.json")
    # A minimal inference bundle; no MuJoCo or PyTorch required for actual inference.
    (target/"robot_interface").mkdir(exist_ok=True)
    for name in ("__init__.py", "observation.py", "policy_runtime.py"):
        shutil.copy2(PROJECT/"robot_interface"/name, target/"robot_interface"/name)
    shutil.copy2(PROJECT/"robot_interface"/"sample_state.json", target/"sample_state.json")
    runtime = PolicyRuntime(target/"policy.onnx", spec)
    env = WheelLegBalanceEnv(model_path=run/"model"/"robot.xml", spec_path=run/"policy_spec.json")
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
    onnx_eval = evaluate(OnnxAgent(runtime), run/"model"/"robot.xml", run/"policy_spec.json", episodes=30, seed=10000)
    report = {"numeric_samples":checked, "max_absolute_action_error":max_error,
              "onnx_validation_passed":True, "closed_loop_evaluation":onnx_eval,
              "hardware_tested":False}
    (run/"onnx-validation.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    (target/"infer_sample.py").write_text('''"""Offline state-to-torque prediction only; no motor commands are sent."""
import json
from pathlib import Path
from robot_interface.observation import load_spec, build_observation
from robot_interface.policy_runtime import PolicyRuntime

root = Path(__file__).resolve().parent
spec = load_spec(root / "policy_spec.json")
state = json.loads((root / "sample_state.json").read_text(encoding="utf-8"))
policy = PolicyRuntime(root / "policy.onnx", spec)
action, torque = policy.infer(build_observation(state, spec))
print(json.dumps({"normalized_action":action.tolist(), "wheel_torque_request_nm":torque.tolist(),
                  "motor_commands_sent":False}, ensure_ascii=False, indent=2))
''', encoding="utf-8")
    print(json.dumps({"deployment_bundle":str(target), "numeric_samples":checked,
                      "max_absolute_action_error":max_error,
                      **{k:v for k,v in onnx_eval.items() if k != "trials"}}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
