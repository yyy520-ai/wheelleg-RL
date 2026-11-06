"""Offline sensor -> observation -> ONNX -> torque example. Does not send motor commands."""
import argparse
import json
from pathlib import Path
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from robot_interface.observation import build_observation, load_spec
from robot_interface.policy_runtime import PolicyRuntime


def main():
    root = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--state", type=Path, default=root / "sample_state.json")
    parser.add_argument("--model", type=Path, default=root / "interface-demo.onnx")
    parser.add_argument("--stdin", action="store_true", help="Read example mc02_state_v1 JSON lines from stdin; no UART connection")
    args = parser.parse_args()
    spec = load_spec(root / "policy_spec.json")
    policy = PolicyRuntime(args.model, spec)
    states = (json.loads(line) for line in sys.stdin if line.strip()) if args.stdin else [json.loads(args.state.read_text(encoding="utf-8"))]
    for state in states:
        obs = build_observation(state, spec)
        action, torque = policy.infer(obs)
        print(json.dumps({
            "state_sequence": state["sequence"],
            "observation_shape": list(obs.shape), "observation": obs.tolist(),
            "normalized_action": action.tolist(), "wheel_torque_request_nm": torque.tolist(),
            "demo_model_zero_output_not_trained": policy.is_demo,
            "motor_commands_sent": False,
        }, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
