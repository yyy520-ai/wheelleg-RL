"""ONNX runtime with explicit schema and tensor shape checks."""
import math
import hashlib
import json
import numpy as np
import onnxruntime as ort

from .observation import (GYRO_SCHEMAS, LEGS_SCHEMA, TORQUE_SCHEMA, LENGTH_SCHEMA, LEG_SCHEMAS, action_size, action_to_command,
                          action_to_torque, gyro_transform_digest, observation_size)


def validate_legs_hardware(spec):
    """Profile 7 has fixed physical limits; older V5 exports stay offline only."""
    if spec.get('observation_schema') == LENGTH_SCHEMA:
        from .observation import validate_length_spec
        validate_length_spec(spec)
        return
    if spec.get('observation_schema') == TORQUE_SCHEMA:
        if (spec.get('action_schema') != 'six_motor_normalized_torque_v1' or
                spec.get('hardware_profile') != 8 or spec.get('hip_torque_scale_nm') != 3.5 or
                spec.get('hip_torque_control') != {
                    'torque_limit_nm': 3.5, 'position_limit_rad': 0.5,
                    'speed_limit_rad_s': 10.0, 'run_pd_enabled': False} or
                spec.get('hip_zero_rad') != [0, 0, 0, 0] or
                spec.get('observation_scale', [])[-4:] != [1/3.5]*4):
            raise ValueError('Profile 8 requires the explicit direct torque contract')
        return
    if (spec.get('observation_schema')!=LEGS_SCHEMA or
            spec.get('action_schema')!='wheel_torque_hip_target_offset_v1' or
            spec.get('hardware_profile')!=7):
        raise ValueError('Leg hardware requires an explicit profile 7 policy contract')
    scale=float(spec['hip_offset_scale_rad'])
    zeros=np.asarray(spec['hip_zero_rad'],dtype=float)
    if not math.isfinite(scale) or not 0<scale<=.5 or zeros.shape!=(4,) or not np.all(zeros==0):
        raise ValueError('Profile 7 requires zero model stance and hip offset scale in (0,0.5]')
    pd=spec.get('hip_pd',{})
    for name,expected in (('kp',50.),('kd',.8),('torque_limit_nm',3.5),('target_rate_rad_s',1.)):
        if not math.isclose(float(pd.get(name,float('nan'))),expected,rel_tol=0,abs_tol=1e-6):
            raise ValueError('Profile 7 hip PD mismatch: '+name)


def hip_control_digest(spec):
    if spec['observation_schema'] == LENGTH_SCHEMA:
        return hashlib.sha256(json.dumps(spec, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest()
    names = (('hardware_profile', 'hip_torque_control', 'hip_torque_scale_nm', 'hip_zero_rad')
             if spec.get('observation_schema') == TORQUE_SCHEMA else
             ('hardware_profile','hip_pd','hip_offset_scale_rad','hip_zero_rad'))
    fields={name:spec[name] for name in names}
    return hashlib.sha256(json.dumps(fields,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


class PolicyRuntime:
    def __init__(self, model_path, spec, *, simulation_only=False, hardware_profile=None):
        if spec["observation_schema"] in LEG_SCHEMAS and not simulation_only:
            expected = spec['hardware_profile']
            if hardware_profile!=expected:
                raise ValueError(f'Policy defaults to simulation only; explicit hardware_profile={expected} required')
            validate_legs_hardware(spec)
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
        self.actions = action_size(spec)
        if self.input.shape != [1, self.n] or self.output.shape != [1, self.actions]:
            raise ValueError(f"Policy shape mismatch: {self.input.shape} -> {self.output.shape}; expected [1,{self.n}] -> [1,{self.actions}]")
        metadata = self.session.get_modelmeta().custom_metadata_map
        if metadata.get("observation_schema") != spec["observation_schema"]:
            raise ValueError("Model metadata and observation schema mismatch")
        if metadata.get("action_schema") != spec["action_schema"]:
            raise ValueError("Model metadata and action schema mismatch")
        if (spec['observation_schema'] in LEG_SCHEMAS and not simulation_only and
                metadata.get('hip_control_sha256')!=hip_control_digest(spec)):
            raise ValueError('Model metadata and hip control contract mismatch; re-export matching policy')
        if (spec["observation_schema"] in GYRO_SCHEMAS and
                metadata.get("gyro_transform_sha256") != gyro_transform_digest(spec)):
            raise ValueError("Model metadata and gyro preprocessing digest mismatch")
        self.is_demo = metadata.get("purpose") == "interface_demo_zero_output_not_trained"

    def infer(self, obs):
        if obs.shape != (1, self.n) or obs.dtype != np.float32 or not np.isfinite(obs).all():
            raise ValueError(f"Observation must be finite float32 [1,{self.n}]")
        action = self.session.run([self.output.name], {self.input.name: obs})[0]
        torque = (action_to_command(action, self.spec)[0] if self.spec["observation_schema"] in LEG_SCHEMAS else
                  action_to_torque(action, self.spec))
        return action, torque
