"""ONNX runtime with explicit schema and tensor shape checks."""
import numpy as np
import onnxruntime as ort

from .observation import GYRO_SCHEMAS, LEGS_SCHEMA, action_to_torque, gyro_transform_digest, observation_size


class PolicyRuntime:
    def __init__(self, model_path, spec):
        if spec["observation_schema"] == LEGS_SCHEMA:
            raise ValueError("V5 leg policies command hip targets, which the MC02 COMMAND frame "
                             "does not carry yet; simulation only")
        self.spec = spec
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(str(model_path), sess_options=options,
                                            providers=["CPUExecutionProvider"])
        inputs, outputs = self.session.get_inputs(), self.session.get_outputs()
        if len(inputs) != 1 or len(outputs) != 1:
            raise ValueError("Expected exactly one observation input and one action output")
        self.input = inputs[0]
        self.output = outputs[0]
        if self.input.type != "tensor(float)" or self.output.type != "tensor(float)":
            raise ValueError("Policy tensors must be float32")
        self.n = observation_size(spec)
        if self.input.shape != [1, self.n] or self.output.shape != [1, 2]:
            raise ValueError(f"Policy shape mismatch: {self.input.shape} -> {self.output.shape}; expected [1,{self.n}] -> [1,2]")
        metadata = self.session.get_modelmeta().custom_metadata_map
        if metadata.get("observation_schema") != spec["observation_schema"]:
            raise ValueError("Model metadata and observation schema mismatch")
        if metadata.get("action_schema") != spec["action_schema"]:
            raise ValueError("Model metadata and action schema mismatch")
        if (spec["observation_schema"] in GYRO_SCHEMAS and
                metadata.get("gyro_transform_sha256") != gyro_transform_digest(spec)):
            raise ValueError("Model metadata and gyro preprocessing digest mismatch")
        self.is_demo = metadata.get("purpose") == "interface_demo_zero_output_not_trained"

    def infer(self, obs):
        if obs.shape != (1, self.n) or obs.dtype != np.float32 or not np.isfinite(obs).all():
            raise ValueError(f"Observation must be finite float32 [1,{self.n}]")
        action = self.session.run([self.output.name], {self.input.name: obs})[0]
        torque = action_to_torque(action, self.spec)
        return action, torque
