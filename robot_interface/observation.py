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
TORQUE_SCHEMA = "wheelleg_balance_v6_torque"
LENGTH_SCHEMA = "wheelleg_v9_length_history_drive_odometry"
LEG_SCHEMAS = (LEGS_SCHEMA, TORQUE_SCHEMA, LENGTH_SCHEMA)
HEADING_SCHEMAS = (HEADING_SCHEMA, *LEG_SCHEMAS)
GYRO_SCHEMAS = (BODY_GYRO_SCHEMA, *HEADING_SCHEMAS)
MOTOR_SCHEMAS = (CW_SCHEMA, *GYRO_SCHEMAS)
TURN_RECOVERY_SECONDS = 8.
TURN_RECOVERY_FIELD = "recent_turn_weight"
ARC_RECOVERY_CONTRACT = {'decay_seconds': TURN_RECOVERY_SECONDS, 'activation': 'arc'}
PROTECTED_ARC_RECOVERY_CONTRACT = {**ARC_RECOVERY_CONTRACT, 'activation': 'arc_except_forward_right'}
ARC_RECOVERY_CONTRACTS = (ARC_RECOVERY_CONTRACT, PROTECTED_ARC_RECOVERY_CONTRACT)


def length_frame_width(spec):
    return (33 if spec.get('leg_motion') else 29) + int('turn_recovery' in spec)


def observation_size(spec):
    if spec["observation_schema"] == LENGTH_SCHEMA:
        return length_frame_width(spec) * int(spec["history_frames"])
    return {HEADING_SCHEMA: 21, LEGS_SCHEMA: 25, TORQUE_SCHEMA: 25}.get(spec["observation_schema"], 18)


def action_size(spec):
    if spec["observation_schema"] == LENGTH_SCHEMA:
        return 4
    return 6 if spec["observation_schema"] in LEG_SCHEMAS else 2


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
    if spec["observation_schema"] == LENGTH_SCHEMA:
        validate_length_spec(spec)
        n = length_frame_width(spec)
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

    def __init__(self, spec=None):
        self.spec = spec if spec and spec.get('observation_schema') == LENGTH_SCHEMA else None
        self.reset()

    def reset(self):
        self.yaw0 = None
        self.command_position = 0.0
        self.command_heading = 0.0
        self.command_xy = np.zeros(2)
        self.odometry_xy = np.zeros(2)
        self.command_velocity = self.command_yaw_rate = 0.0
        self.recent_turn_weight = 0.
        self.motion_elapsed_s = 0.
        self.motion_origin_s = 0.
        self.motion_cancelled_at_s = None

    def __call__(self, state):
        yaw = yaw_from_quaternion(state["quaternion_wxyz"])
        velocity = vector(state["wheel_velocity_rad_s"], 2, "wheel_velocity_rad_s")
        t = int(state["sample_time_us"])
        dt = 0.0
        if self.yaw0 is None:
            self.yaw0 = self.yaw = yaw
            self.travel = np.zeros(2)
        else:
            previous_yaw = self.yaw-self.yaw0
            dt = ((t - self.t) % (1 << 32)) * 1e-6   # MCU microsecond counter is uint32
            if self.spec and dt > .1:
                raise ValueError('Command clock gap exceeds 100ms; reset control cycle')
            self.motion_elapsed_s += dt
            self.travel = self.travel + velocity*dt
            self.yaw += (yaw - self.yaw + np.pi) % (2*np.pi) - np.pi
            if self.spec:
                midpoint = .5*(previous_yaw+self.yaw-self.yaw0)
                speed = .5*self.spec['wheel_radius_m']*(-velocity[0]+velocity[1])
                self.odometry_xy += speed*dt*np.array([np.cos(midpoint),np.sin(midpoint)])
        if self.spec:
            v = float(state.get('command_velocity_m_s', 0.))
            w = float(state.get('command_yaw_rate_rad_s', 0.))
            if (not np.isfinite([v,w]).all() or abs(v) > self.spec['velocity_command']['max_m_s']+1e-6
                    or abs(w) > self.spec['yaw_command']['max_rad_s']+1e-6):
                raise ValueError('Drive command outside policy limits')
            self.command_velocity += float(np.clip(v-self.command_velocity,
                -self.spec['velocity_command']['acceleration_m_s2']*dt,
                self.spec['velocity_command']['acceleration_m_s2']*dt))
            self.command_yaw_rate += float(np.clip(w-self.command_yaw_rate,
                -self.spec['yaw_command']['acceleration_rad_s2']*dt,
                self.spec['yaw_command']['acceleration_rad_s2']*dt))
            if 'turn_recovery' in self.spec:
                # Fast entry on a genuine turn, then a continuous decay after release.
                activity = min(1., 2.*abs(self.command_yaw_rate)/self.spec['yaw_command']['max_rad_s'])
                recovery = self.spec['turn_recovery']
                if recovery in ARC_RECOVERY_CONTRACTS:
                    activity = min(activity, 2.*abs(self.command_velocity)/self.spec['velocity_command']['max_m_s'])
                if (recovery == PROTECTED_ARC_RECOVERY_CONTRACT and
                        self.command_velocity > 0. and self.command_yaw_rate < 0.):
                    activity = 0.
                    self.recent_turn_weight = 0.
                self.recent_turn_weight = max(activity, self.recent_turn_weight-dt/TURN_RECOVERY_SECONDS)
            midpoint = self.command_heading + .5*self.command_yaw_rate*dt
            self.command_xy += self.command_velocity*dt*np.array([np.cos(midpoint),np.sin(midpoint)])
            self.command_heading += self.command_yaw_rate*dt
            self.command_position += self.command_velocity*dt
        else:
            self.command_position += float(state.get('command_velocity_m_s',0.))*dt
        self.t = t
        result = {**state, "heading_rad": self.yaw - self.yaw0, "wheel_travel_rad": self.travel.tolist(),
                  "command_position_m": self.command_position}
        if self.spec:
            relative_yaw = self.yaw-self.yaw0
            c,s = np.cos(relative_yaw),np.sin(relative_yaw)
            error = self.odometry_xy-self.command_xy
            result.update(command_velocity_m_s=self.command_velocity,
                          command_yaw_rate_rad_s=self.command_yaw_rate,
                          command_heading_rad=self.command_heading, command_xy_m=self.command_xy.tolist(),
                          odometry_xy_m=self.odometry_xy.tolist(),
                          odometry_path_error_body_m=[float(c*error[0]+s*error[1]),float(-s*error[0]+c*error[1])])
            if 'turn_recovery' in self.spec:
                result[TURN_RECOVERY_FIELD] = self.recent_turn_weight
            if self.spec.get('leg_motion'):
                from .leg_motion import reference, CONTRACT, _smooth
                if state.get('leg_motion_restart',False):
                    # A neutral-armed remote trigger follows an initial 5 s RUN
                    # hold. Rebase only this reference, preserving odometry/history.
                    self.motion_origin_s=self.motion_elapsed_s-CONTRACT['start_s']
                    self.motion_cancelled_at_s=None
                program_elapsed=self.motion_elapsed_s-self.motion_origin_s
                offset, rate = reference(program_elapsed, state.get('leg_motion_program'), self.spec)
                if state.get('leg_motion_cancel',False) and self.motion_cancelled_at_s is None:
                    self.motion_cancelled_at_s = self.motion_elapsed_s
                if self.motion_cancelled_at_s is not None:
                    fade, derivative = _smooth((self.motion_elapsed_s-self.motion_cancelled_at_s)/CONTRACT['ramp_s'])
                    rate = rate*(1.-fade)-offset*derivative/CONTRACT['ramp_s']
                    offset = offset*(1.-fade)
                result.update(leg_reference_offset_m=offset.tolist(),
                              leg_reference_velocity_m_s=rate.tolist(),
                              leg_motion_elapsed_s=self.motion_elapsed_s,
                              leg_motion_program_elapsed_s=program_elapsed,
                              leg_motion_cancelled=self.motion_cancelled_at_s is not None)
        return result


def build_observation(state, spec, history=None):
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
        travel = vector(state["wheel_travel_rad"], 2, "wheel_travel_rad")
        if spec["observation_schema"] == LENGTH_SCHEMA:
            # Subtract the commanded path in model wheel coordinates. Returning
            # the stick to zero freezes the target without resetting odometry.
            cmd = float(state["command_velocity_m_s"])
            if not np.isfinite(cmd) or abs(cmd) > spec['velocity_command']['max_m_s']+1e-6:
                raise ValueError('Velocity command outside policy limits')
            position = float(state['command_position_m'])
            if not np.isfinite(position):
                raise ValueError('Invalid commanded position')
            yaw_command = float(state['command_yaw_rate_rad_s'])
            target_heading = float(state['command_heading_rad'])
            if (not np.isfinite([yaw_command,target_heading]).all() or
                    abs(yaw_command) > spec['yaw_command']['max_rad_s']+1e-6):
                raise ValueError('Invalid yaw command')
            paths = position + np.array([1.,-1.])*.5*spec['wheel_track_m']*target_heading
            travel = travel - np.array([-1.,1.])*paths/spec['wheel_radius_m']
        heading = state['heading_rad'] - (target_heading if spec['observation_schema'] == LENGTH_SCHEMA else 0.)
        values = np.concatenate([values, vector([heading], 1, "heading_error_rad"), travel])
    if spec["observation_schema"] == LEGS_SCHEMA:
        # Profile 7: last request used by MCU PD, offset from hip_zero_rad (rad).
        values = np.concatenate([values, vector(state["previous_hip_target_offset_rad"], 4,
                                                "previous_hip_target_offset_rad")])
    if spec["observation_schema"] == TORQUE_SCHEMA:
        previous = vector(state["previous_hip_torque_nm"], 4, "previous_hip_torque_nm")
        if np.max(np.abs(previous)) > float(spec["hip_torque_scale_nm"]) + 1e-5:
            raise ValueError("Previous hip torque exceeds policy range")
        values = np.concatenate([values, previous])
    if spec['observation_schema'] == LENGTH_SCHEMA:
        values = np.r_[values, vector(state['previous_hip_target_offset_rad'], 4, 'previous_hip_target_offset_rad'), cmd, yaw_command,
                       vector(state['odometry_path_error_body_m'],2,'odometry_path_error_body_m')]
        if spec.get('leg_motion'):
            values = np.r_[values, vector(state['leg_reference_offset_m'],2,'leg_reference_offset_m'),
                           vector(state['leg_reference_velocity_m_s'],2,'leg_reference_velocity_m_s')]
        if 'turn_recovery' in spec:
            weight = vector([state[TURN_RECOVERY_FIELD]], 1, TURN_RECOVERY_FIELD)
            if not 0 <= weight[0] <= 1:
                raise ValueError('Recent turn weight must be in [0,1]')
            values = np.r_[values, weight]
    scales = vector(spec["observation_scale"], len(values), "observation_scale")
    if not np.all(scales > 0):
        raise ValueError("Observation scales must be positive")
    if np.max(np.abs(state["previous_wheel_torque_nm"])) > float(spec["wheel_torque_scale_nm"]) + 1e-5:
        raise ValueError("Applied wheel torque exceeds this policy's configured range")
    obs = np.clip(values * scales, -spec["observation_clip"], spec["observation_clip"])
    obs = obs.astype(np.float32)
    if spec['observation_schema'] == LENGTH_SCHEMA:
        if history is None:
            raise ValueError('Length policy requires a per-cycle ObservationHistory')
        return history.append(obs, state['sample_time_us'])
    return obs[None, :]


def action_to_torque(action, spec):
    a = np.asarray(action, dtype=np.float32)
    if a.shape != (1, 2) or not np.isfinite(a).all():
        raise ValueError("Policy must output finite float values with shape [1,2]")
    return np.clip(a[0], -1, 1) * float(spec["wheel_torque_scale_nm"])


def action_to_command(action, spec, leg_reference_offset_m=None):
    """V5: normalized [w1, w2, h1..h4] -> wheel torques (N*m) and hip PD target offsets (rad)."""
    if spec['observation_schema'] == LENGTH_SCHEMA:
        from .leg_geometry import joint_targets
        from .leg_motion import commanded_lengths
        a = np.asarray(action, dtype=np.float32)
        if a.shape != (1,4) or not np.isfinite(a).all():
            raise ValueError('Length policy requires four finite actions')
        a = np.clip(a[0], -1, 1)
        return a[:2]*float(spec['wheel_torque_scale_nm']), joint_targets(
            commanded_lengths(a[2:], spec, leg_reference_offset_m), spec)
    a = np.asarray(action, dtype=np.float32)
    if a.shape != (1, 6) or not np.isfinite(a).all():
        raise ValueError("Leg policy must output finite float values with shape [1,6]")
    a = np.clip(a[0], -1, 1)
    scale = (spec["hip_torque_scale_nm"] if spec["observation_schema"] == TORQUE_SCHEMA
             else spec["hip_offset_scale_rad"])
    return a[:2] * float(spec["wheel_torque_scale_nm"]), a[2:] * float(scale)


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


class ObservationHistory:
    """Oldest first, repeat first frame on reset; duplicate timestamps replace newest."""
    def __init__(self, spec):
        self.count = int(spec.get('history_frames', 1))
        self.reset()

    def reset(self):
        self.frames, self.timestamp = [], None

    def append(self, frame, timestamp):
        if not self.frames:
            self.frames = [frame.copy() for _ in range(self.count)]
        elif timestamp == self.timestamp:
            self.frames[-1] = frame.copy()
        else:
            delta = (int(timestamp)-int(self.timestamp)) % (1 << 32)
            if delta > 100000:
                raise ValueError('Observation history clock gap exceeds 100ms; reset control cycle')
            self.frames = self.frames[1:] + [frame.copy()]
        self.timestamp = timestamp
        return np.concatenate(self.frames)[None, :]


def validate_length_spec(spec):
    from .leg_geometry import validate_geometry
    from .leg_motion import is_visible, motion_action_schema, validate_contract
    if (type(spec.get('history_frames')) is not int or not 5 <= spec['history_frames'] <= 10 or
            spec.get('history_order') != 'oldest_to_newest_repeat_first' or
            spec.get('hardware_profile') != 9 or
            spec.get('action_schema') != (motion_action_schema(spec) if spec.get('leg_motion') else 'wheel_torque_right_left_leg_length_v1') or
            spec.get('hip_zero_rad') != [0,0,0,0] or
            spec.get('hip_pd') != {'kp':50., 'kd':.8, 'torque_limit_nm':3.5, 'target_rate_rad_s':1.}):
        raise ValueError('Length/history/PD contract mismatch')
    if spec.get('leg_motion'):
        validate_contract(spec)
    if 'turn_recovery' in spec and (
            not is_visible(spec) or spec['turn_recovery'] not in (
                {'decay_seconds': TURN_RECOVERY_SECONDS}, *ARC_RECOVERY_CONTRACTS)
            or spec['observation_fields'][33:] != [TURN_RECOVERY_FIELD]
            or spec['observation_scale'][33:] != [1.]):
        raise ValueError('Turn recovery observation contract mismatch')
    v = spec.get('velocity_command', {})
    if (v.get('semantics') != 'forward_speed_hold_position_at_zero' or
            type(v.get('rc_channel')) is not int or not 0 <= v['rc_channel'] < 5 or
            v.get('rc_sign') not in (-1,1) or not 0 < v.get('max_m_s', 0) <= .2 or
            not 0 <= v.get('deadband', -1) < .3 or v.get('rc_range') != 660):
        raise ValueError('Velocity command contract mismatch')
    if spec.get('wheel_radius_m') != .03860195637:
        raise ValueError('Wheel radius mismatch')
    if spec.get('odometry') != {'method':'wheel_speed_midpoint_quaternion_yaw_v1','frame':'body_forward_left',
            'wheel_forward_signs':[-1,1],'reset':'each control cycle',
            'position_source':'encoder_integration_not_absolute_localization'}:
        raise ValueError('Odometry contract mismatch')
    if (not np.isfinite(v.get('acceleration_m_s2',np.nan)) or not 0 < v['acceleration_m_s2'] <= .5):
        raise ValueError('Velocity acceleration limit mismatch')
    w = spec.get('yaw_command',{})
    if (w.get('semantics') != 'yaw_rate_hold_heading_at_zero' or
            type(w.get('rc_channel')) is not int or not 0 <= w['rc_channel'] < 5 or
            w['rc_channel'] == v['rc_channel'] or w.get('rc_sign') not in (-1,1) or
            not np.isfinite(w.get('max_rad_s',np.nan)) or not 0 < w['max_rad_s'] <= 1. or
            not 0 <= w.get('deadband',-1) < .3 or w.get('rc_range') != 660 or
            not np.isfinite(w.get('acceleration_rad_s2',np.nan)) or not 0 < w['acceleration_rad_s2'] <= 2. or
            not np.isfinite(spec.get('wheel_track_m',np.nan)) or not .1 < spec['wheel_track_m'] < .5):
        raise ValueError('Yaw/track command contract mismatch')
    validate_geometry(spec)


def remote_velocity(channels, spec):
    """Raw centered DBUS channels -> signed, deadband-rescaled forward m/s."""
    return _remote_axis(channels,spec['velocity_command'],'max_m_s')


def remote_yaw_rate(channels, spec):
    """Positive command turns the body left about +Z."""
    return _remote_axis(channels,spec['yaw_command'],'max_rad_s')


def remote_centered(channels,spec):
    ch = vector(channels,5,'rc_channels')
    return all(abs(ch[axis['rc_channel']]) <= axis['rc_range']*axis['deadband']
               for axis in (spec['velocity_command'],spec['yaw_command']))


def _remote_axis(channels,v,maximum_key):
    ch = vector(channels, 5, 'rc_channels')
    if (np.abs(ch) > 660).any():
        raise ValueError('RC channels outside DBUS range')
    stick = ch[v['rc_channel']]*v['rc_sign']/v['rc_range']
    magnitude = max(0., abs(stick)-v['deadband'])/(1.-v['deadband'])
    return float(np.sign(stick)*magnitude*v[maximum_key])
