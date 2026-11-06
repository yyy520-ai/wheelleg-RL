"""Build a ZERO-output ONNX interface example, not a balancing controller."""
from pathlib import Path
import json

import numpy as np
import onnx
from onnx import TensorProto, helper, numpy_helper


def main():
    root = Path(__file__).resolve().parent
    spec = json.loads((root / 'policy_spec.json').read_text(encoding='utf-8'))
    graph = helper.make_graph([
        helper.make_node("MatMul", ["observation", "zero_weights"], ["action"]),
    ], "zero_output_interface_demo", [helper.make_tensor_value_info("observation", TensorProto.FLOAT, [1, 18])],
       [helper.make_tensor_value_info("action", TensorProto.FLOAT, [1, 2])],
       [numpy_helper.from_array(np.zeros((18, 2), dtype=np.float32), "zero_weights")])
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid("", 13)], ir_version=10)
    helper.set_model_props(model, {
        "observation_schema": spec['observation_schema'],
        "action_schema": spec['action_schema'],
        "purpose": "interface_demo_zero_output_not_trained",
    })
    onnx.checker.check_model(model)
    target = root / "interface-demo.onnx"
    onnx.save(model, target)
    print(f"Created ZERO-output interface demo, not a trained policy: {target}")


if __name__ == "__main__":
    main()
