"""Offline state-to-torque prediction only; no motor commands are sent."""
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
