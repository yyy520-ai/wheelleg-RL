"""Build a ZERO-output ONNX interface example, not a balancing controller."""
from pathlib import Path

import numpy as np
import onnx
from onnx import TensorProto, helper, numpy_helper

if __package__:
    from .observation import BODY_GYRO_SCHEMA, gyro_transform_digest, load_spec
else:
    from observation import BODY_GYRO_SCHEMA, gyro_transform_digest, load_spec


def main():
    root = Path(__file__).resolve().parent
    spec = load_spec(root / 'policy_spec.json')
    graph = helper.make_graph([
        helper.make_node("MatMul", ["observation", "zero_weights"], ["action"]),
    ], "zero_output_interface_demo", [helper.make_tensor_value_info("observation", TensorProto.FLOAT, [1, 18])],
       [helper.make_tensor_value_info("action", TensorProto.FLOAT, [1, 2])],
       [numpy_helper.from_array(np.zeros((18, 2), dtype=np.float32), "zero_weights")])
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid("", 13)], ir_version=10)
    metadata = {
        "observation_schema": spec['observation_schema'],
        "action_schema": spec['action_schema'],
        "purpose": "interface_demo_zero_output_not_trained",
    }
    if spec["observation_schema"] == BODY_GYRO_SCHEMA:
        metadata["gyro_transform_sha256"] = gyro_transform_digest(spec)
    helper.set_model_props(model, metadata)
    onnx.checker.check_model(model)
    target = root / "interface-demo.onnx"
    onnx.save(model, target)
    print(f"Created ZERO-output interface demo, not a trained policy: {target}")


if __name__ == "__main__":
    main()
