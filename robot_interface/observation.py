"""One observation implementation shared by simulation and deployment."""
import hashlib
import json
from pathlib import Path

import numpy as np

SCHEMA = "wheelleg_balance_v1"
CW_SCHEMA = "wheelleg_balance_motor_directions_v2"
BODY_GYRO_SCHEMA = "wheelleg_balance_motor_directions_v3"
# V3 plus heading (yaw since control start) and per-wheel travel since control start.
HEADING_SCHEMA = "wheelleg_balance_motor_directions_v4_heading"
# V4 plus the previous hip target offsets; the policy also commands the four hip PD targets.
LEGS_SCHEMA = "wheelleg_balance_v5_legs"
HEADING_SCHEMAS = (HEADING_SCHEMA, LEGS_SCHEMA)
GYRO_SCHEMAS = (BODY_GYRO_SCHEMA, HEADING_SCHEMA, LEGS_SCHEMA)
MOTOR_SCHEMAS = (CW_SCHEMA, BODY_GYRO_SCHEMA, HEADING_SCHEMA, LEGS_SCHEMA)


def observation_size(spec):
    return {HEADING_SCHEMA: 21, LEGS_SCHEMA: 25}.get(spec["observation_schema"], 18)


def action_size(spec):
    return 6 if spec["observation_schema"] == LEGS_SCHEMA else 2


def validate_gyro_preprocessing(spec):
    """Validate the V3/V4 body gyro contract; older schemas pass through unchanged."""
    if spec.get("observation_schema") not in GYRO_SCHEMAS:
        return np.eye(3)
    preprocessing = spec.get("gyro_preprocessing")
    if not isinstance(preprocessing, dict):
        raise ValueError("V3 policy requires gyro_preprocessing")
    if (preprocessing.get("input_frame") != "base_link" or
            preprocessing.get("policy_frame") != "legacy_base_inertial"):
        raise ValueError("Gyro frames must be base_link -> legacy_base_inertial")
    try:
        rotation = np.asarray(preprocessing.get("body_to_policy"), dtype=np.float64)
    except (TypeError, ValueError) as exc:
        raise ValueError("body_to_policy must be a finite 3x3 rotation") from exc
    if rotation.shape != (3, 3) or not np.isfinite(rotation).all():
        raise ValueError("body_to_policy must be a finite 3x3 rotation")
    if (not np.allclose(rotation.T @ rotation, np.eye(3), rtol=0, atol=1e-8) or
            not np.isclose(np.linalg.det(rotation), 1.0, rtol=0, atol=1e-8)):
        raise ValueError("body_to_policy must be orthonormal with determinant +1")
    return rotation


def gyro_transform_digest(spec):
    """Bind ONNX metadata to the exact declared gyro preprocessing contract."""
    validate_gyro_preprocessing(spec)
    if "gyro_preprocessing" not in spec:
        raise ValueError("Policy has no gyro_preprocessing to hash")
    payload = json.dumps(spec["gyro_preprocessing"], sort_keys=True,
                         separators=(",", ":"), allow_nan=False).encode("utf-8")
    return hashlib.sha256(payload).hexdigest()


def load_spec(path):
    spec = json.loads(Path(path).read_text(encoding="utf-8"))
    if spec["observation_schema"] not in (SCHEMA, *MOTOR_SCHEMAS):
        raise ValueError("Unsupported observation schema")
    n = observation_size(spec)
    if len(spec["observation_scale"]) != n or len(spec["hip_zero_rad"]) != 4:
        raise ValueError(f"Expected {n} observation scales and 4 hip zero references")
    validate_gyro_preprocessing(spec)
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


def yaw_from_quaternion(q_wxyz):
    """Heading of the body x axis projected on the world horizontal plane."""
    w, x, y, z = vector(q_wxyz, 4, "quaternion_wxyz")
    return float(np.arctan2(2*(x*y + w*z), 1 - 2*(y*y + z*z)))


class HeadingTracker:
    """Adds heading_rad and wheel_travel_rad (both relative to the first state) to states.

    Shared by simulation and the Pi so both compute identical inputs: heading is the
    unwrapped quaternion yaw change, wheel travel integrates the reported wheel velocity
    over the MCU sample clock. Call reset() at the start of every control cycle.
    """

    def __init__(self):
        self.reset()

    def reset(self):
        self.yaw0 = None

    def __call__(self, state):
        yaw = yaw_from_quaternion(state["quaternion_wxyz"])
        velocity = vector(state["wheel_velocity_rad_s"], 2, "wheel_velocity_rad_s")
        t = int(state["sample_time_us"])
        if self.yaw0 is None:
            self.yaw0 = self.yaw = yaw
            self.travel = np.zeros(2)
        else:
            dt = ((t - self.t) % (1 << 32)) * 1e-6   # MCU microsecond counter is uint32
            self.travel = self.travel + velocity*dt
            self.yaw += (yaw - self.yaw + np.pi) % (2*np.pi) - np.pi
        self.t = t
        return {**state, "heading_rad": self.yaw - self.yaw0, "wheel_travel_rad": self.travel.tolist()}


def build_observation(state, spec):
    """Return float32 [1,18] (V4: [1,21]). No simulated position/velocity truth is required."""
    if state.get("schema") != "mc02_state_v1":
        raise ValueError("State packet schema mismatch")
    expected = 'dm_cw_m3508_ccw_v2' if spec['observation_schema'] in MOTOR_SCHEMAS else 'legacy_mjcf_v1'
    if state.get('joint_coordinate_convention', 'legacy_mjcf_v1') != expected:
        raise ValueError('State and policy joint coordinate conventions differ')
    if not state.get("imu_valid", False) or state.get("fault_flags") != 0:
        raise ValueError("IMU invalid or lower-controller fault: inhibit policy commands")
    gyro_body = vector(state["gyro_body_rad_s"], 3, "gyro_body_rad_s")
    gyro_policy = validate_gyro_preprocessing(spec) @ gyro_body
    values = np.concatenate([
        projected_gravity(state["quaternion_wxyz"]),
        gyro_policy,
        vector(state["hip_position_rad"], 4, "hip_position_rad") - vector(spec["hip_zero_rad"], 4, "hip_zero_rad"),
        vector(state["hip_velocity_rad_s"], 4, "hip_velocity_rad_s"),
        vector(state["wheel_velocity_rad_s"], 2, "wheel_velocity_rad_s"),
        vector(state["previous_wheel_torque_nm"], 2, "previous_wheel_torque_nm") / float(spec["wheel_torque_scale_nm"]),
    ])
    if spec["observation_schema"] in HEADING_SCHEMAS:
        if "heading_rad" not in state:
            raise ValueError("V4 policy needs heading_rad/wheel_travel_rad: pass the state through HeadingTracker")
        values = np.concatenate([values, vector([state["heading_rad"]], 1, "heading_rad"),
                                 vector(state["wheel_travel_rad"], 2, "wheel_travel_rad")])
    if spec["observation_schema"] == LEGS_SCHEMA:
        # Hip PD targets the host sent last, as offsets from hip_zero_rad (rad).
        values = np.concatenate([values, vector(state["previous_hip_target_offset_rad"], 4,
                                                "previous_hip_target_offset_rad")])
    scales = vector(spec["observation_scale"], observation_size(spec), "observation_scale")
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


def action_to_command(action, spec):
    """V5: normalized [w1, w2, h1..h4] -> wheel torques (N*m) and hip PD target offsets (rad)."""
    a = np.asarray(action, dtype=np.float32)
    if a.shape != (1, 6) or not np.isfinite(a).all():
        raise ValueError("Leg policy must output finite float values with shape [1,6]")
    a = np.clip(a[0], -1, 1)
    return a[:2] * float(spec["wheel_torque_scale_nm"]), a[2:] * float(spec["hip_offset_scale_rad"])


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
    # mjOBJ_BODY local output follows the inertial principal axes, not base_link.
    # Use world angular velocity and explicitly rotate to the protocol body frame.
    mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, base, velocity, 0)
    gyro_body = data.xmat[base].reshape(3, 3).T @ velocity[:3]
    return {
        "schema": "mc02_state_v1", "sequence": sequence,
        "joint_coordinate_convention": ('dm_cw_m3508_ccw_v2' if mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_NUMERIC, 'motor_hardware_directions_v2') >= 0 else 'legacy_mjcf_v1'),
        "sample_time_us": int(round(data.time * 1e6)),
        "imu_valid": True, "fault_flags": 0,
        "quaternion_wxyz": data.xquat[base].tolist(),
        "gyro_body_rad_s": gyro_body.tolist(),
        "hip_position_rad": data.qpos[model.jnt_qposadr[jids[:4]]].tolist(),
        "hip_velocity_rad_s": data.qvel[model.jnt_dofadr[jids[:4]]].tolist(),
        "wheel_velocity_rad_s": data.qvel[model.jnt_dofadr[jids[4:]]].tolist(),
        "previous_wheel_torque_nm": list(previous_torque_nm),
        # Simulation stand-in for the host's last sent hip targets; the env overwrites it for V5.
        "previous_hip_target_offset_rad": [0.0, 0.0, 0.0, 0.0],
    }
