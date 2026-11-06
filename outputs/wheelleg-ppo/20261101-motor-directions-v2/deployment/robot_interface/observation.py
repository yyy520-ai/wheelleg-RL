"""One observation implementation shared by simulation and deployment."""
import json
from pathlib import Path

import numpy as np

SCHEMA = "wheelleg_balance_v1"
CW_SCHEMA = "wheelleg_balance_motor_directions_v2"


def load_spec(path):
    spec = json.loads(Path(path).read_text(encoding="utf-8"))
    if spec["observation_schema"] not in (SCHEMA, CW_SCHEMA):
        raise ValueError("Unsupported observation schema")
    if len(spec["observation_scale"]) != 18 or len(spec["hip_zero_rad"]) != 4:
        raise ValueError("Expected 18 observation scales and 4 hip zero references")
    return spec


def vector(value, length, name):
    result = np.asarray(value, dtype=np.float64)
    if result.shape != (length,) or not np.isfinite(result).all():
        raise ValueError(f"{name} must contain {length} finite numbers")
    return result


def projected_gravity(q_wxyz):
    """R(body->world).T @ [0,0,-1]; IMU mounting must be corrected upstream."""
    q = vector(q_wxyz, 4, "quaternion_wxyz")
    norm = np.linalg.norm(q)
    if not 0.8 < norm < 1.2:
        raise ValueError("Invalid quaternion norm; check order and attitude estimator")
    w, x, y, z = q / norm
    # Negative third row of R(body->world). This vector has no acceleration units.
    return np.array([2*(w*y - x*z), -2*(y*z + w*x), -1 + 2*(x*x + y*y)])


def build_observation(state, spec):
    """Return float32 [1,18]. No simulated position/velocity truth is required."""
    if state.get("schema") != "mc02_state_v1":
        raise ValueError("State packet schema mismatch")
    expected = 'dm_cw_m3508_ccw_v2' if spec['observation_schema'] == CW_SCHEMA else 'legacy_mjcf_v1'
    if state.get('joint_coordinate_convention', 'legacy_mjcf_v1') != expected:
        raise ValueError('State and policy joint coordinate conventions differ')
    if not state.get("imu_valid", False) or state.get("fault_flags") != 0:
        raise ValueError("IMU invalid or lower-controller fault: inhibit policy commands")
    values = np.concatenate([
        projected_gravity(state["quaternion_wxyz"]),
        vector(state["gyro_body_rad_s"], 3, "gyro_body_rad_s"),
        vector(state["hip_position_rad"], 4, "hip_position_rad") - vector(spec["hip_zero_rad"], 4, "hip_zero_rad"),
        vector(state["hip_velocity_rad_s"], 4, "hip_velocity_rad_s"),
        vector(state["wheel_velocity_rad_s"], 2, "wheel_velocity_rad_s"),
        vector(state["previous_wheel_torque_nm"], 2, "previous_wheel_torque_nm") / float(spec["wheel_torque_scale_nm"]),
    ])
    scales = vector(spec["observation_scale"], 18, "observation_scale")
    if not np.all(scales > 0):
        raise ValueError("Observation scales must be positive")
    if np.max(np.abs(state["previous_wheel_torque_nm"])) > float(spec["wheel_torque_scale_nm"]) + 1e-5:
        raise ValueError("Applied wheel torque exceeds this policy's configured range")
    obs = np.clip(values * scales, -spec["observation_clip"], spec["observation_clip"])
    return obs.astype(np.float32)[None, :]


def action_to_torque(action, spec):
    a = np.asarray(action, dtype=np.float32)
    if a.shape != (1, 2) or not np.isfinite(a).all():
        raise ValueError("Policy must output finite float values with shape [1,2]")
    return np.clip(a[0], -1, 1) * float(spec["wheel_torque_scale_nm"])


def state_from_mujoco(model, data, previous_torque_nm, sequence):
    """Simulation counterpart of the future MC02 state packet; imports MuJoCo lazily."""
    import mujoco
    hip_names = ["1腿大腿_joint", "2腿大腿_joint", "3大腿_joint", "4大腿_joint"]
    wheel_names = ["1腿轮_joint", "2腿轮_joint"]
    jids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in hip_names + wheel_names]
    if min(jids) < 0:
        raise ValueError("Robot joint names do not match observation contract")
    base = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
    velocity = np.zeros(6)
    mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, base, velocity, 1)
    return {
        "schema": "mc02_state_v1", "sequence": sequence,
        "joint_coordinate_convention": ('dm_cw_m3508_ccw_v2' if mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_NUMERIC, 'motor_hardware_directions_v2') >= 0 else 'legacy_mjcf_v1'),
        "sample_time_us": int(round(data.time * 1e6)),
        "imu_valid": True, "fault_flags": 0,
        "quaternion_wxyz": data.xquat[base].tolist(),
        "gyro_body_rad_s": velocity[:3].tolist(),
        "hip_position_rad": data.qpos[model.jnt_qposadr[jids[:4]]].tolist(),
        "hip_velocity_rad_s": data.qvel[model.jnt_dofadr[jids[:4]]].tolist(),
        "wheel_velocity_rad_s": data.qvel[model.jnt_dofadr[jids[4:]]].tolist(),
        "previous_wheel_torque_nm": list(previous_torque_nm),
    }
