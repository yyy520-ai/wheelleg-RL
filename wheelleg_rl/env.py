"""Full 3D balance and drive task: wheel torque plus PD leg lengths."""
from functools import lru_cache
from pathlib import Path
import xml.etree.ElementTree as ET
import time

import gymnasium as gym
from gymnasium import spaces
import mujoco
import numpy as np

import json

from .wheel_backlash import WheelBacklash
from .wheel_friction import MODES as FRICTION_MODES, WheelFriction
from robot_interface.observation import (GYRO_SCHEMAS, HEADING_SCHEMAS, LEGS_SCHEMA, TORQUE_SCHEMA, LENGTH_SCHEMA, ObservationHistory, LEG_SCHEMAS, MOTOR_SCHEMAS, HeadingTracker,
                                         action_size, action_to_command, action_to_torque, build_observation,
                                         load_spec, observation_size, state_from_mujoco)

PROJECT = Path(__file__).resolve().parents[1]
DEFAULT_MODEL = PROJECT / "模型" / "local_mveopfa7_g1s23n_mjcf_stl" / "robot.ground-scene.xml"
DEFAULT_SPEC = PROJECT / "robot_interface" / "policy_spec_v9_drive.json"
DELAY_PARAMS = Path(__file__).with_name("control_delay_20261106.json")
DELAY_MODES = ("none", "measured")


@lru_cache(maxsize=4)
def model_inputs(path):
    path = Path(path)
    xml = path.read_text(encoding="utf-8")
    assets = {x.get("file"): (path.parent / x.get("file")).read_bytes()
              for x in ET.fromstring(xml).findall("./asset/mesh")}
    return xml, assets


class WheelLegBalanceEnv(gym.Env):
    metadata = {"render_modes": ["human", "rgb_array"], "render_fps": 100}

    def __init__(self, model_path=DEFAULT_MODEL, spec_path=DEFAULT_SPEC, render_mode=None,
                 episode_seconds=10.0, reset_pitch_deg=3.0, wheel_friction="none", wheel_torque_cap_nm=None,
                 wheel_armature=None, control_delay="none", heading_penalty=0.0, drift_penalty=0.05,
                 extra_delay_ms=(0, 0), wheel_torque_gain=(1.0, 1.0), wheel_backlash_deg=(0.0, 0.0),
                 action_rate_penalty=0.02, hip_pose_penalty=0.2, wheel_friction_params=None,
                 travel_limit_m=1.0, position_reward_weight=0.0, position_reward_scale_m=0.05,
                 stillness_reward_weight=0.0, stillness_speed_scale_m_s=0.03,
                 recenter_reward_weight=0.0, reward_gamma=0.999,
                 hip_action_rate_penalty=None, reset_forward_speed_m_s=0.0,
                 reset_position_range_m=0.0, position_reward_mode='gaussian', command_max_m_s=0.0,
                 command_max_yaw_rad_s=0.0, command_hold_seconds=(3.,12.),
                 tracking_reward_weights=(0.,0.,0.), tracking_reward_scales=(.04,.15,.15),
                 domain_randomization=None, training_stand_probability=0.,
                 training_pulse_probability=0., response_reward_weight=0.,
                 training_brake_probability=0., parking_velocity_gain=0.,
                 parking_return_speed_m_s=.03, parking_hold_reward_weight=0., parking_outward_penalty=0.,
                 training_motion_probability=0., motion_tracking_weight=4., motion_roll_weight=1.,
                 replay_mode=False):
        super().__init__()
        if (not np.isfinite([training_motion_probability,motion_tracking_weight,motion_roll_weight]).all() or
                not 0 <= training_motion_probability <= 1 or min(motion_tracking_weight,motion_roll_weight) < 0):
            raise ValueError('Invalid motion training probability/reward weights')
        self.training_motion_probability = float(training_motion_probability)
        self.motion_tracking_weight, self.motion_roll_weight = motion_tracking_weight, motion_roll_weight
        self.motion_difficulty = .25
        self.motion_program = {'mode':'off'}
        self.motion_offset = self.motion_velocity = np.zeros(2)
        if not np.isfinite(training_stand_probability) or not 0 <= training_stand_probability <= 1:
            raise ValueError('Standing episode probability must be in [0,1]')
        if not np.isfinite(training_pulse_probability) or not 0 <= training_pulse_probability <= 1:
            raise ValueError('Pulse episode probability must be in [0,1]')
        if not np.isfinite(response_reward_weight) or response_reward_weight < 0:
            raise ValueError('Response reward weight must be finite and nonnegative')
        self.training_pulse_probability = float(training_pulse_probability)
        self.response_reward_weight = float(response_reward_weight)
        if not np.isfinite(training_brake_probability) or not 0 <= training_brake_probability <= 1:
            raise ValueError('Braking episode probability must be in [0,1]')
        if not all(np.isfinite(x) and x >= 0 for x in
                   (parking_velocity_gain,parking_hold_reward_weight,parking_outward_penalty)):
            raise ValueError('Parking reward gains must be finite and nonnegative')
        if not np.isfinite(parking_return_speed_m_s) or not 0 < parking_return_speed_m_s <= .05:
            raise ValueError('Parking return speed must be in (0,.05] m/s')
        self.training_brake_probability=float(training_brake_probability)
        self.parking_velocity_gain=float(parking_velocity_gain)
        self.parking_return_speed_m_s=float(parking_return_speed_m_s)
        self.parking_hold_reward_weight=float(parking_hold_reward_weight)
        self.parking_outward_penalty=float(parking_outward_penalty)
        self.training_stand_probability=float(training_stand_probability)
        self.tracking_reward_weights=np.asarray(tracking_reward_weights,float)
        self.tracking_reward_scales=np.asarray(tracking_reward_scales,float)
        if (self.tracking_reward_weights.shape != (3,) or self.tracking_reward_scales.shape != (3,) or
                not np.isfinite(self.tracking_reward_weights).all() or not np.isfinite(self.tracking_reward_scales).all() or
                (self.tracking_reward_weights < 0).any() or (self.tracking_reward_scales <= 0).any()):
            raise ValueError('Tracking reward needs three finite nonnegative weights and positive scales')
        self.command_hold_seconds=np.asarray(command_hold_seconds,float)
        if (self.command_hold_seconds.shape != (2,) or not np.isfinite(self.command_hold_seconds).all() or
                not 1 <= self.command_hold_seconds[0] <= self.command_hold_seconds[1] <= 20):
            raise ValueError('Command hold interval must be within 1..20 seconds')
        # Interactive replay needs room to explore without changing the training
        # and qualification boundary used by all existing callers.
        maximum_travel = 20.0 if replay_mode else 1.0
        if not np.isfinite(travel_limit_m) or not 0 < travel_limit_m <= maximum_travel:
            raise ValueError(f'Travel limit must be in (0, {maximum_travel:g}] metres')
        self.travel_limit_m = float(travel_limit_m)
        weights = (position_reward_weight, stillness_reward_weight, recenter_reward_weight)
        if not all(np.isfinite(x) and x >= 0 for x in weights):
            raise ValueError('Stationary reward weights must be finite and nonnegative')
        if not all(np.isfinite(x) and x > 0 for x in
                   (position_reward_scale_m, stillness_speed_scale_m_s)):
            raise ValueError('Stationary reward scales must be finite and positive')
        if not np.isfinite(reward_gamma) or not 0 < reward_gamma <= 1:
            raise ValueError('Reward gamma must be in (0, 1]')
        if hip_action_rate_penalty is not None and (
                not np.isfinite(hip_action_rate_penalty) or hip_action_rate_penalty < 0):
            raise ValueError('Hip action rate penalty must be finite and nonnegative')
        self.position_reward_weight = float(position_reward_weight)
        self.position_reward_scale_m = float(position_reward_scale_m)
        if position_reward_mode not in ('gaussian', 'inverse_distance'):
            raise ValueError('Position reward mode must be gaussian or inverse_distance')
        self.position_reward_mode = position_reward_mode
        self.stillness_reward_weight = float(stillness_reward_weight)
        self.stillness_speed_scale_m_s = float(stillness_speed_scale_m_s)
        self.recenter_reward_weight = float(recenter_reward_weight)
        self.reward_gamma = float(reward_gamma)
        self.hip_action_rate_penalty = hip_action_rate_penalty
        if not np.isfinite(reset_forward_speed_m_s) or not 0 <= reset_forward_speed_m_s <= .2:
            raise ValueError('Initial forward speed range must be in [0, 0.2] m/s')
        self.reset_forward_speed_m_s = float(reset_forward_speed_m_s)
        if not np.isfinite(reset_position_range_m) or not 0 <= reset_position_range_m <= .2:
            raise ValueError('Initial position error range must be in [0, 0.2] metres')
        self.reset_position_range_m = float(reset_position_range_m)
        if render_mode not in (None, "human", "rgb_array"):
            raise ValueError("Unknown render mode")
        self.render_mode = render_mode
        self.model_path = Path(model_path).resolve()
        self.policy_spec = load_spec(spec_path)
        if self.training_motion_probability and not self.policy_spec.get('leg_motion'):
            raise ValueError('Motion training requires the motion observation/action contract')
        xml, assets = model_inputs(str(self.model_path))
        self.model = mujoco.MjModel.from_xml_string(xml, assets)
        clockwise = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_NUMERIC, 'motor_hardware_directions_v2') >= 0
        if clockwise != (self.policy_spec['observation_schema'] in MOTOR_SCHEMAS):
            raise ValueError('MJCF and policy use different joint coordinate conventions')
        self.data = mujoco.MjData(self.model)
        self.dt = 1 / self.policy_spec["proposed_policy_rate_hz"]
        self.frame_skip = round(self.dt / self.model.opt.timestep)
        if not np.isclose(self.frame_skip*self.model.opt.timestep, self.dt):
            raise ValueError("Policy period must be a multiple of physics timestep")
        self.max_steps = round(episode_seconds / self.dt)
        self.reset_pitch_deg = reset_pitch_deg
        # Hardware ground mode clips each wheel request to +-0.8 N*m; None keeps the 2.8 actuator range.
        self.wheel_torque_cap_nm = float(wheel_torque_cap_nm or self.policy_spec["wheel_torque_scale_nm"])
        if wheel_friction not in FRICTION_MODES:
            raise ValueError(f"wheel_friction must be one of {FRICTION_MODES}")
        friction_args = {} if wheel_friction_params is None else {'params_path': wheel_friction_params}
        self.friction = None if wheel_friction == "none" else WheelFriction(self.model, wheel_friction, **friction_args)
        # Reflected motor rotor inertia (kg*m^2). The CAD wheel alone is 7.5e-5; the 2026-11-05
        # airborne breakaway accelerations give ~0.0045 total per wheel. None keeps the MJCF value (0).
        self.wheel_armature = wheel_armature
        # Sample -> wheel torque applied delay. "measured": per step, drawn from the hardware
        # RUN log distribution (median 16 ms) + 1 ms motor response; the observed previous
        # torque is then the torque in effect at the sample instant, as the MC02 reports it.
        if control_delay not in DELAY_MODES:
            raise ValueError(f"control_delay must be one of {DELAY_MODES}")
        self.control_delay = control_delay
        if control_delay == "measured":
            d = json.loads(DELAY_PARAMS.read_text(encoding="utf-8"))
            self.delay_values = np.array(d["delay_ms"]) + d["motor_response_ms"]
            self.delay_probs = np.array(d["counts"], float) / sum(d["counts"])
        # Per-episode ranges for what the 2026-11-06 hardware run suggests the sim is missing
        # (7 Hz saturated limit cycle): unmeasured latency after the MC02 applies the command
        # (C620 loop, CAN timing; not visible in the echoed torque), per-wheel torque constant
        # error and gearbox backlash. Defaults are off and keep old results reproducible.
        self.extra_delay_ms = tuple(int(x) for x in extra_delay_ms)
        self.wheel_torque_gain = tuple(float(x) for x in wheel_torque_gain)
        self.wheel_backlash_deg = tuple(float(x) for x in wheel_backlash_deg)
        self.backlash = WheelBacklash(wheel_armature or 0.0044, self.model.opt.timestep)
        self.extra_delay = 0
        self.torque_gain = np.ones(2)
        # Training reward weights are saved in each run config.
        self.heading_penalty, self.drift_penalty = float(heading_penalty), float(drift_penalty)
        self.action_rate_penalty = float(action_rate_penalty)
        # V5 legs: the policy also sets the four hip PD targets (offsets from hip_zero_rad, normalized
        # actions 2..5). -k*|a_hip|^2 keeps the legs near the calibrated stance unless they help.
        self.legs = self.policy_spec['observation_schema'] in LEG_SCHEMAS
        self.length_control = self.policy_spec['observation_schema'] == LENGTH_SCHEMA
        self.history = ObservationHistory(self.policy_spec)
        if not np.isfinite(command_max_m_s) or not 0 <= command_max_m_s <= self.policy_spec.get('velocity_command', {}).get('max_m_s', 0):
            raise ValueError('Training velocity command exceeds spec')
        self.command_max_m_s = float(command_max_m_s)
        if self.training_pulse_probability > 0 and self.command_max_m_s < .025:
            raise ValueError('Pulse curriculum requires maximum speed at least .025 m/s')
        if self.training_brake_probability > 0 and self.command_max_m_s < .06:
            raise ValueError('Braking curriculum requires maximum speed at least .06 m/s')
        if not np.isfinite(command_max_yaw_rad_s) or not 0 <= command_max_yaw_rad_s <= self.policy_spec.get('yaw_command',{}).get('max_rad_s',0.):
            raise ValueError('Training yaw command exceeds spec')
        self.command_max_yaw_rad_s = float(command_max_yaw_rad_s)
        self.curriculum_stage = 'mixed'
        self.command_velocity = 0.
        self.command_yaw_rate = 0.
        self.command_position = 0.
        self.fixed_command = None
        self.direct_torque = self.policy_spec['observation_schema'] == TORQUE_SCHEMA
        if self.direct_torque or self.length_control:
            from robot_interface.policy_runtime import validate_legs_hardware
            validate_legs_hardware(self.policy_spec)
        self.hip_pose_penalty = float(hip_pose_penalty)
        self.hip_zero = np.asarray(self.policy_spec["hip_zero_rad"], float)
        self.heading_tracker = HeadingTracker(self.policy_spec) if self.policy_spec['observation_schema'] in HEADING_SCHEMAS else None
        self.obs_size = observation_size(self.policy_spec)
        self.observation_space = spaces.Box(-10, 10, shape=(self.obs_size,), dtype=np.float32)
        self.action_space = spaces.Box(-1, 1, shape=(action_size(self.policy_spec),), dtype=np.float32)
        self.base = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
        self.domain_randomization = dict(domain_randomization or {})
        self.domain_scale=1.
        domain_limits={'base_mass_scale':(.8,1.2),'base_com_x_m':(-.01,.01),
                       'imu_pitch_bias_deg':(-2.,2.),'gyro_bias_rad_s':(-.03,.03)}
        for name,bounds in self.domain_randomization.items():
            limits=domain_limits.get(name)
            values=np.asarray(bounds,float)
            if (limits is None or values.shape != (2,) or not np.isfinite(values).all() or
                    not limits[0] <= values[0] <= values[1] <= limits[1]):
                raise ValueError('Invalid domain randomization range: '+name)
        self.nominal_base_mass=float(self.model.body_mass[self.base])
        self.nominal_base_inertia=self.model.body_inertia[self.base].copy()
        self.nominal_base_com=self.model.body_ipos[self.base].copy()
        self.imu_pitch_bias_rad=0.
        self.gyro_bias_rad_s=np.zeros(3)
        self.domain_draw={}
        self.ground = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "ground")
        names = self.policy_spec["joint_order"] + self.policy_spec["wheel_order"]
        self.joints = np.array([mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in names])
        self.qidx = self.model.jnt_qposadr[self.joints]
        self.vidx = self.model.jnt_dofadr[self.joints]
        if wheel_armature is not None:
            self.model.dof_armature[self.vidx[4:]] = wheel_armature
        self.wheels = [mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, f"wheel_{i}_contact") for i in (1, 2)]
        self.radius = float(self.model.geom_size[self.wheels[0], 0])
        self.previous_torque = np.zeros(2, np.float32)
        self.previous_action = np.zeros(self.action_space.shape, np.float32)
        self.applied_torque = np.zeros(2)
        self.hip_target = self.hip_zero.copy()
        self.hip_pd_target = self.hip_zero.copy()
        self.hip_submitted_torque = np.zeros(4)
        self.pending = []   # [(apply_time_ms, wheel torque, hip target)]
        self.steps = 0
        self.viewer = None
        self.renderer = None
        self.camera_distance = .8
        self.camera_fixed_height = False
        self.start_xy = np.zeros(2)
        self._wall = 0
        self._finished = False
        self.interactive_control = None
        assert self.model.nu == 6
        np.testing.assert_allclose(self.model.actuator_ctrlrange[:, 1], [3.5]*4 + [2.8]*2)

    def _obs(self):
        state = state_from_mujoco(self.model, self.data, self.previous_torque, self.steps)
        if self.imu_pitch_bias_rad:
            bias=np.array([np.cos(self.imu_pitch_bias_rad/2),0.,np.sin(self.imu_pitch_bias_rad/2),0.])
            observed=np.zeros(4)
            mujoco.mju_mulQuat(observed,np.asarray(state['quaternion_wxyz']),bias)
            state['quaternion_wxyz']=observed.tolist()
        state['gyro_body_rad_s']=(np.asarray(state['gyro_body_rad_s'])+self.gyro_bias_rad_s).tolist()
        if self.policy_spec['observation_schema'] not in GYRO_SCHEMAS:
            # Historical checkpoints expect inertial-frame gyro despite the old
            # field name. Keep offline replay faithful; hardware RUN requires V3.
            legacy_velocity = np.zeros(6)
            mujoco.mj_objectVelocity(self.model, self.data, mujoco.mjtObj.mjOBJ_BODY,
                                    self.base, legacy_velocity, 1)
            state['gyro_body_rad_s'] = legacy_velocity[:3].tolist()
        if self.length_control:
            state['command_velocity_m_s'] = self.command_velocity
            state['command_yaw_rate_rad_s'] = self.command_yaw_rate
            if self.policy_spec.get('leg_motion'):
                state['leg_motion_program'] = self.motion_program
                # Match profile 9: a raw post-deadband stick command latches
                # cancellation before slew limiting, including short taps.
                state['leg_motion_cancel'] = bool(self.command_velocity or self.command_yaw_rate or
                    (self.motion_cancel_at_s is not None and self.steps*self.dt >= self.motion_cancel_at_s))
        if self.interactive_control is not None:
            state = self.interactive_control.observe(self, state)
        if self.heading_tracker is not None:
            state = self.heading_tracker(state)
            self.observed_wheel_travel_rad = np.asarray(state['wheel_travel_rad'])
            if self.policy_spec.get('leg_motion'):
                self.motion_offset = np.asarray(state['leg_reference_offset_m'])
                self.motion_velocity = np.asarray(state['leg_reference_velocity_m_s'])
        if self.direct_torque:
            state['previous_hip_torque_nm'] = self.hip_submitted_torque.tolist()
        elif self.legs:
            # Match profile 7: the last request that reached the local MCU PD.
            state["previous_hip_target_offset_rad"] = (
                self.hip_target-self.hip_zero if self.policy_spec.get('hardware_profile') in (7,9) else
                self.previous_action[2:]*float(self.policy_spec['hip_offset_scale_rad'])).tolist()
        return build_observation(state, self.policy_spec, self.history)[0]

    def _advance(self, now):
        """Commands reach the MC02 at their drawn delay; hip targets take effect there (local PD),
        wheel torques `extra_delay` ms later."""
        while self.pending and self.pending[0][0] <= now + 1e-9:
            at, torque, hip = self.pending.pop(0)
            self.mcu_torque = torque
            self.hip_target = hip
            self.in_motor.append((at + self.extra_delay, torque))
        while self.in_motor and self.in_motor[0][0] <= now + 1e-9:
            self.applied_torque = self.in_motor.pop(0)[1]

    def _kinematics(self):
        mat = self.data.xmat[self.base].reshape(3, 3)
        pitch = float(np.arctan2(-mat[2, 0], np.sqrt(mat[0, 0]**2 + mat[1, 0]**2)))
        roll = float(np.arctan2(mat[2, 1], mat[2, 2]))
        velocity = np.zeros(6)
        mujoco.mj_objectVelocity(self.model, self.data, mujoco.mjtObj.mjOBJ_BODY, self.base, velocity, 0)
        return pitch, roll, velocity

    def _yaw(self):
        m = self.data.xmat[self.base].reshape(3, 3)
        return float(np.arctan2(m[1, 0], m[0, 0]))

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        options = options or {}
        if self.domain_randomization:
            def draw(name,default):
                lo,hi=self.domain_randomization.get(name,(default,default))
                return float(self.np_random.uniform(lo,hi)) if hi>lo else float(lo)
            mass=draw('base_mass_scale',1.)
            com=draw('base_com_x_m',0.)
            mass=1.+(mass-1.)*self.domain_scale
            com*=self.domain_scale
            self.imu_pitch_bias_rad=np.deg2rad(draw('imu_pitch_bias_deg',0.))*self.domain_scale
            lo,hi=self.domain_randomization.get('gyro_bias_rad_s',(0.,0.))
            self.gyro_bias_rad_s=self.np_random.uniform(lo,hi,3) if hi>lo else np.full(3,lo)
            self.gyro_bias_rad_s*=self.domain_scale
            self.model.body_mass[self.base]=self.nominal_base_mass*mass
            self.model.body_inertia[self.base]=self.nominal_base_inertia*mass
            self.model.body_ipos[self.base]=self.nominal_base_com+[com,0.,0.]
            mujoco.mj_setConst(self.model,self.data)
            self.domain_draw={'base_mass_scale':mass,'base_com_x_m':com,
                'imu_pitch_bias_deg':float(np.rad2deg(self.imu_pitch_bias_rad)),
                'gyro_bias_rad_s':self.gyro_bias_rad_s.tolist()}
        mujoco.mj_resetDataKeyframe(self.model, self.data, 0)
        pitch = np.deg2rad(options.get("pitch_deg", self.np_random.uniform(-self.reset_pitch_deg, self.reset_pitch_deg)))
        roll = np.deg2rad(options.get("roll_deg", self.np_random.uniform(-0.1, 0.1)))
        quaternion = np.zeros(4)
        mujoco.mju_euler2Quat(quaternion, np.array([roll, pitch, 0.0]), "xyz")
        self.data.qpos[3:7] = quaternion
        mujoco.mj_forward(self.model, self.data)
        # Cylinder support height along the world vertical, including small roll.
        bottoms = []
        for g in self.wheels:
            axis_z = self.data.geom_xmat[g].reshape(3, 3)[2, 2]
            extent = self.radius*np.sqrt(max(0, 1-axis_z*axis_z)) + self.model.geom_size[g, 1]*abs(axis_z)
            bottoms.append(self.data.geom_xpos[g, 2] - extent)
        self.data.qpos[2] += 0.001 - min(bottoms)
        self.data.qvel[4] = options.get("pitch_rate_rad_s", self.np_random.uniform(-0.05, 0.05))
        speed = options.get('forward_speed_m_s')
        if speed is None:
            speed = (self.np_random.uniform(-self.reset_forward_speed_m_s, self.reset_forward_speed_m_s)
                     if self.reset_forward_speed_m_s else 0.0)
        if not np.isfinite(speed) or abs(speed) > .2:
            raise ValueError('Initial forward speed must be finite and within +/-0.2 m/s')
        self.data.qvel[0] = speed
        self.data.ctrl[:] = 0
        self.data.qfrc_applied[:] = 0
        if self.friction is not None:
            self.friction.reset(self.np_random)
        self.command_velocity = float(options.get('command_velocity_m_s', 0.))
        self.command_yaw_rate = float(options.get('command_yaw_rate_rad_s',0.))
        self.fixed_command = options.get('command_velocity_m_s')
        self.fixed_yaw_command = options.get('command_yaw_rate_rad_s')
        self.command_schedule = options.get('command_schedule_s', [])
        self.yaw_schedule = options.get('yaw_schedule_s',[])
        if self.command_schedule:
            schedule = np.asarray(self.command_schedule, float)
            if (schedule.ndim != 2 or schedule.shape[1] != 2 or not np.isfinite(schedule).all() or
                    (schedule[:,0] < 0).any() or (np.diff(schedule[:,0]) <= 0).any() or
                    (np.abs(schedule[:,1]) > self.policy_spec['velocity_command']['max_m_s']).any()):
                raise ValueError('Invalid velocity command schedule')
        if self.yaw_schedule:
            schedule = np.asarray(self.yaw_schedule,float)
            if (schedule.ndim != 2 or schedule.shape[1] != 2 or not np.isfinite(schedule).all() or
                    (schedule[:,0] < 0).any() or (np.diff(schedule[:,0]) <= 0).any() or
                    (np.abs(schedule[:,1]) > self.policy_spec['yaw_command']['max_rad_s']).any()):
                raise ValueError('Invalid yaw command schedule')
        maximum = self.policy_spec.get('velocity_command', {}).get('max_m_s', 0.)
        if not np.isfinite(self.command_velocity) or abs(self.command_velocity) > maximum:
            raise ValueError('Reset velocity command exceeds spec')
        if not np.isfinite(self.command_yaw_rate) or abs(self.command_yaw_rate) > self.policy_spec.get('yaw_command',{}).get('max_rad_s',0.):
            raise ValueError('Reset yaw command exceeds spec')
        self.command_position = 0.
        self.next_command_step=round(5/self.dt)
        self.body_forward_distance=0.
        self.history.reset()
        self.previous_torque[:] = 0
        self.previous_action[:] = 0
        self.applied_torque = np.zeros(2)
        self.mcu_torque = np.zeros(2)
        self.hip_target = np.zeros(4) if self.direct_torque else self.hip_zero.copy()
        self.hip_pd_target = self.hip_zero.copy()
        self.hip_submitted_torque = np.zeros(4)
        self.pending = []
        self.in_motor = []
        # Drawn only when a range is set, so default episodes use the same RNG stream as before.
        lo, hi = self.extra_delay_ms
        self.extra_delay = int(self.np_random.integers(lo, hi + 1)) if hi > lo else lo
        lo, hi = self.wheel_torque_gain
        self.torque_gain = self.np_random.uniform(lo, hi, 2) if hi > lo else np.full(2, lo)
        lo, hi = self.wheel_backlash_deg
        gap = self.np_random.uniform(lo, hi, 2) if hi > lo else np.full(2, lo)
        self.backlash.reset(np.deg2rad(gap), self.np_random)
        self.episode_stand=(self.training_stand_probability > 0 and
                            self.np_random.random() < self.training_stand_probability)
        self.episode_pulse = (not self.episode_stand and self.training_pulse_probability > 0 and
            not self.command_schedule and not self.yaw_schedule and
            self.fixed_command is None and self.fixed_yaw_command is None and
            self.np_random.random() < self.training_pulse_probability)
        self.episode_brake = (not self.episode_stand and not self.episode_pulse and
            self.training_brake_probability > 0 and not self.command_schedule and not self.yaw_schedule and
            self.fixed_command is None and self.fixed_yaw_command is None and
            self.np_random.random() < self.training_brake_probability)
        self.motion_program = {'mode':'off'}
        self.motion_episode = self.motion_driving = False
        self.motion_cancel_at_s = options.get('motion_cancel_at_s')
        if self.motion_cancel_at_s is not None and (not np.isfinite(self.motion_cancel_at_s) or self.motion_cancel_at_s < 0):
            raise ValueError('Invalid motion cancellation time')
        if self.policy_spec.get('leg_motion'):
            from robot_interface.leg_motion import validate_program
            if 'leg_motion' in options:
                self.motion_program = validate_program(options['leg_motion'], self.policy_spec)
            elif (self.training_motion_probability and not self.command_schedule and not self.yaw_schedule and
                  self.fixed_command is None and self.fixed_yaw_command is None and
                  self.np_random.random() < self.training_motion_probability):
                self.motion_episode = True
                mode = str(self.np_random.choice(['heave','sway']))
                from robot_interface.leg_motion import is_dance
                contract = self.policy_spec['leg_motion']
                amplitude = self.np_random.uniform(.003 if is_dance(self.policy_spec) else .001,
                                                  contract['max_amplitude_m'])*self.motion_difficulty
                self.motion_program = validate_program({'mode':mode,'amplitude_m':amplitude,
                    'period_s':self.np_random.uniform(contract['period_range_s'][0],8.),'duration_s':20.},self.policy_spec)
                self.motion_driving = mode == 'heave' and self.np_random.random() < .2
                if self.motion_driving:
                    self.next_command_step = round(9./self.dt)
                if self.np_random.random() < .2:
                    self.motion_cancel_at_s = float(self.np_random.uniform(9.,18.))
        self.response_until_step = 0
        self.steps = 0
        self._finished = False
        mujoco.mj_forward(self.model, self.data)
        self.start_xy = self.data.xpos[self.base, :2].copy()
        self.start_yaw = self._yaw()
        self.start_forward = np.array([np.cos(self.start_yaw), np.sin(self.start_yaw)])
        self.start_left = np.array([-np.sin(self.start_yaw), np.cos(self.start_yaw)])
        # Signs follow the actual mirrored joint axes, rather than assuming both
        # relative wheel encoders increase when the robot travels forwards.
        self.wheel_forward_signs = np.sign([
            np.dot(np.cross(self.data.xaxis[joint], [0., 0., 1.])[:2], self.start_forward)
            for joint in self.joints[4:]])
        offset = options.get('forward_position_offset_m')
        if offset is None:
            # Retain exact RNG replay when this training curriculum is disabled.
            offset = (self.np_random.uniform(-self.reset_position_range_m, self.reset_position_range_m)
                      if self.reset_position_range_m and self.np_random.random() < .5 else 0.0)
        if not np.isfinite(offset) or abs(offset) > .2:
            raise ValueError('Initial position error must be finite and within +/-0.2 metres')
        # Offset the target reference, not the physical robot. This represents a
        # known encoder displacement from a previous reference, with the same
        # error in both the reward and the hardware-compatible observation.
        self.start_xy -= self.start_forward * offset
        self.position_potential = self._position_potential(offset)
        self.observed_wheel_travel_rad = np.zeros(2)
        self.start_height = float(self.data.xpos[self.base, 2])
        self.yaw = 0.0
        if self.heading_tracker is not None:
            self.heading_tracker.reset()
        self._wall = time.perf_counter()
        obs = self._obs()
        if offset:
            if self.heading_tracker is None:
                raise ValueError('Position error curriculum requires wheel travel observations')
            self.heading_tracker.travel += self.wheel_forward_signs * offset/self.radius
            if self.length_control:
                self.heading_tracker.odometry_xy += [offset,0.]
            self.history.reset()
            obs = self._obs()
        return obs, {"initial_pitch_deg": float(np.rad2deg(pitch)),
                     "domain_randomization_draw":self.domain_draw.copy(),
                     "initial_forward_position_offset_m": float(offset)}

    def _position_potential(self, drift):
        distance = abs(drift) / self.position_reward_scale_m
        if self.position_reward_mode == 'inverse_distance':
            # Keep a bounded, nonnegative position bonus and an informative
            # shaping signal beyond 10 cm, where the narrow Gaussian is flat.
            return float(1. / (1. + distance))
        return float(np.exp(-distance**2))

    def set_curriculum(self, progress):
        """Episode commands progress from stand to straight, turn, then mixed driving."""
        stage = 'stand' if progress < .1 else 'straight' if progress < .35 else 'turn' if progress < .6 else 'mixed'
        self.curriculum_stage = stage
        self.motion_difficulty = .25+.75*min(1.,max(0.,progress))
        return stage

    def set_robustness(self, progress):
        """Grow training uncertainty over the first half; evaluation stays full."""
        self.domain_scale=.25+.75*min(1.,max(0.,float(progress))/.5)
        return self.domain_scale

    def _sample_drive_command(self):
        """Include pure rotation and long holds, as used by the validation tasks."""
        if self.curriculum_stage=='stand':
            task='stand'
        elif self.curriculum_stage=='straight':
            task=self.np_random.choice(['stand','straight'],p=[.25,.75])
        elif self.curriculum_stage=='turn':
            task=self.np_random.choice(['stand','straight','turn'],p=[.25,.25,.5])
        else:
            task=self.np_random.choice(['stand','straight','turn','arc'],p=[.25,.3,.25,.2])
        scale=.5 if self.curriculum_stage in ('straight','turn') else 1.
        def signed(maximum):
            return float(self.np_random.choice([-1.,1.])*self.np_random.uniform(.3,1.)*maximum*scale)
        speed=signed(self.command_max_m_s) if task in ('straight','arc') else 0.
        yaw=signed(self.command_max_yaw_rad_s) if task in ('turn','arc') else 0.
        return speed,yaw

    def _tracking_reward(self,speed_error,yaw_rate_error,heading_error):
        errors=np.array([speed_error,yaw_rate_error,heading_error])
        terms=self.tracking_reward_weights/(1.+(errors/self.tracking_reward_scales)**2)
        return dict(zip(('velocity','yaw_rate','heading'),map(float,terms)))

    def _stationary_reward(self, drift, speed, terminated):
        """Bounded position/speed bonuses and discounted potential shaping.

        Reward may use simulation truth; the policy still receives only the
        shared hardware observation. True terminals have zero next potential;
        time limits retain it because PPO bootstraps their value.
        """
        potential = self._position_potential(drift)
        stillness = float(np.exp(-(speed / self.stillness_speed_scale_m_s)**2))
        shaping = self.reward_gamma * (0.0 if terminated else potential) - self.position_potential
        self.position_potential = potential
        return {'position': self.position_reward_weight * potential,
                'stillness': self.stillness_reward_weight * stillness,
                'recenter': self.recenter_reward_weight * shaping}

    def _parking_objective(self, error_xy, velocity_xy, command_speed, command_yaw_rate, direction_xy=(1.,0.)):
        """Training-only reference: moving toward the stopped target is useful.

        The command path, observations, actions and physical controller stay intact.
        Distance and velocity must both be small to earn the full hold bonus.
        """
        active = (self.length_control and self.parking_velocity_gain > 0 and
                  abs(self.command_velocity) < 1e-6 and abs(self.command_yaw_rate) < 1e-6 and
                  abs(command_yaw_rate) <= .01)
        reference = np.zeros(2)
        terms = {'hold':0.,'outward':0.}
        if active:
            error_xy,velocity_xy = np.asarray(error_xy),np.asarray(velocity_xy)
            distance = float(np.linalg.norm(error_xy))
            correction = -self.parking_velocity_gain*error_xy
            norm = float(np.linalg.norm(correction))
            if norm > self.parking_return_speed_m_s:
                correction *= self.parking_return_speed_m_s/norm
            target_velocity = np.asarray(direction_xy)*command_speed
            reference = target_velocity+correction
            speed = float(np.linalg.norm(velocity_xy))
            if abs(command_speed) <= .001:
                terms['hold'] = (self.parking_hold_reward_weight*self._position_potential(distance)*
                                 np.exp(-(speed/self.stillness_speed_scale_m_s)**2))
            outward = max(0.,float(np.dot(error_xy,velocity_xy-target_velocity))/max(distance,1e-9))
            terms['outward'] = -self.parking_outward_penalty*outward**2/(.02**2+outward**2)
        return active,reference,terms

    def step(self, action):
        if self._finished:
            raise RuntimeError("Call reset after episode termination")
        action = np.asarray(action, dtype=np.float32)
        if action.shape != self.action_space.shape or not np.isfinite(action).all():
            raise ValueError(f"Expected {self.action_space.shape[0]} finite normalized actions")
        action = np.clip(action, -1, 1)
        previous_raw_command = self.command_velocity
        if self.length_control:
            for at, command in self.command_schedule:
                if self.steps*self.dt >= at:
                    self.command_velocity = command
            for at, command in self.yaw_schedule:
                if self.steps*self.dt >= at:
                    self.command_yaw_rate = command
            if (self.command_max_m_s or self.command_max_yaw_rad_s) and self.steps >= self.next_command_step:
                if self.motion_episode:
                    speed = float(self.np_random.choice([-1.,0.,1.]))*.03 if self.motion_driving else 0.
                    yaw, hold = 0., self.np_random.uniform(3.,6.)
                elif self.episode_brake:
                    speed = (0. if abs(self.command_velocity) > 0 else
                             self.np_random.choice([-1.,1.])*self.np_random.uniform(.06,self.command_max_m_s))
                    yaw = 0.
                    hold = self.np_random.uniform(2.,5.) if speed else self.np_random.uniform(3.,6.)
                elif self.episode_pulse:
                    speed = (0. if abs(self.command_velocity) > 0 else
                             self.np_random.choice([-1.,1.])*self.np_random.uniform(.025,min(.08,self.command_max_m_s)))
                    yaw = 0.
                    hold = self.np_random.uniform(1.,2.5) if speed else self.np_random.uniform(2.,4.)
                else:
                    speed,yaw=(0.,0.) if self.episode_stand else self._sample_drive_command()
                    hold = self.np_random.uniform(*self.command_hold_seconds)
                self.next_command_step=self.steps+round(hold/self.dt)
                if not self.command_schedule and self.fixed_command is None:
                    self.command_velocity = speed
                if not self.yaw_schedule and self.fixed_yaw_command is None:
                    self.command_yaw_rate = yaw
        if (abs(previous_raw_command) >= .02) != (abs(self.command_velocity) >= .02):
            self.response_until_step = self.steps+round((1.5 if abs(self.command_velocity) >= .02 else 1.)/self.dt)
        previous_action = self.previous_action.copy()
        self.previous_action[:] = action
        if self.legs:
            torques, hip_offset = action_to_command(action[None, :], self.policy_spec, self.motion_offset)
            hip = hip_offset if self.direct_torque else self.hip_zero + hip_offset
        else:
            torques, hip = action_to_torque(action[None, :], self.policy_spec), self.hip_zero
        torques = np.clip(torques, -self.wheel_torque_cap_nm, self.wheel_torque_cap_nm)
        breakaways = []
        body_contact = False
        numerical_failure = False
        actual_peak_hips = 0.0
        step_ms = round(self.dt*1000)
        t0 = self.steps*step_ms
        if self.control_delay == "none":
            self.pending = [(t0, torques, hip)]
        else:
            at = t0 + int(self.np_random.choice(self.delay_values, p=self.delay_probs))
            # A newer command that arrives first supersedes older ones still in flight.
            self.pending = [p for p in self.pending if p[0] < at] + [(at, torques, hip)]
        for j in range(self.frame_skip):
            now = t0 + j*self.model.opt.timestep*1000
            self._advance(now)
            if self.legs and not self.direct_torque:
                rate=self.policy_spec['hip_pd'].get('target_rate_rad_s')
                if rate is not None:
                    self.hip_pd_target += np.clip(self.hip_target-self.hip_pd_target,
                                                 -rate*self.model.opt.timestep,rate*self.model.opt.timestep)
                else:
                    self.hip_pd_target=self.hip_target.copy()  # Historical V5 replay.
            else:
                self.hip_pd_target=self.hip_target
            if self.direct_torque:
                self.data.ctrl[:4] = self.hip_target
                self.hip_submitted_torque = self.data.ctrl[:4].copy()
            else:
                self.data.ctrl[:4] = np.clip(-50*(self.data.qpos[self.qidx[:4]] - self.hip_pd_target)
                                             -0.8*self.data.qvel[self.vidx[:4]], -3.5, 3.5)
            self.data.ctrl[4:] = self.torque_gain*self.backlash(self.applied_torque, self.data.qvel[self.vidx[4:]])
            if self.friction is not None:
                breakaways += self.friction.apply(self.data)
            mujoco.mj_step(self.model, self.data)
            actual_peak_hips = max(actual_peak_hips, float(np.abs(self.data.qfrc_actuator[self.vidx[:4]]).max()))
            if not np.isfinite(self.data.qpos).all() or not np.isfinite(self.data.qvel).all() or any(w.number for w in self.data.warning):
                numerical_failure = True
                break
            for c in self.data.contact:
                pair = {int(c.geom1), int(c.geom2)}
                if self.ground in pair and c.dist <= 0 and next(g for g in pair if g != self.ground) not in self.wheels:
                    body_contact = True
        self.steps += 1
        self._advance(t0 + step_ms)
        # MC02 reports the command it has applied at the next sample (before the extra motor-side
        # latency, gain and backlash); without delay this is `torques`.
        self.previous_torque[:] = self.mcu_torque
        if numerical_failure:
            self._finished = True
            return np.zeros(self.obs_size, np.float32), -10.0, True, False, {"reason": "numerical_failure", "success": False}
        mujoco.mj_forward(self.model, self.data)
        # Advance the shared command filter/odometry once at the sample time.
        # Deployment uses the same implementation and timestamp integration.
        obs = self._obs()
        self.command_position = self.heading_tracker.command_position if self.length_control else 0.
        pitch, roll, velocity = self._kinematics()
        target_delta = self.heading_tracker.command_xy if self.length_control else np.zeros(2)
        target_xy = self.start_xy + self.start_forward*target_delta[0] + self.start_left*target_delta[1]
        drift = float(np.linalg.norm(self.data.xpos[self.base, :2] - target_xy))
        command_heading = self.heading_tracker.command_heading if self.length_control else 0.
        command_speed = self.heading_tracker.command_velocity if self.length_control else 0.
        command_yaw_rate = self.heading_tracker.command_yaw_rate if self.length_control else 0.
        direction = self.start_forward*np.cos(command_heading)+self.start_left*np.sin(command_heading)
        velocity_error = velocity[3:5] - direction*command_speed
        parking_active,parking_reference,parking_terms = self._parking_objective(
            self.data.xpos[self.base,:2]-target_xy,velocity[3:5],command_speed,command_yaw_rate,direction)
        reward_velocity_error = velocity[3:5]-parking_reference if parking_active else velocity_error
        gaps = [np.linalg.norm(self.data.site_xpos[int(self.model.eq_obj1id[i])] - self.data.site_xpos[int(self.model.eq_obj2id[i])]) for i in range(self.model.neq)]
        reason = None
        if body_contact:
            reason = "nonwheel_ground_contact"
        elif max(abs(pitch), abs(roll)) > np.deg2rad(20):
            reason = "tilt_limit"
        elif drift > self.travel_limit_m:
            reason = "travel_limit"
        elif np.max(np.abs(self.data.qvel[self.vidx[4:]])) > 100:
            reason = "wheel_speed_limit"
        elif max(gaps) > 0.005:
            reason = "closure_error"
        if self.direct_torque:
            if np.max(np.abs(self.data.qpos[self.qidx[:4]] - self.hip_zero)) > .5:
                reason = 'hip_position_limit'
            elif np.max(np.abs(self.data.qvel[self.vidx[:4]])) > 10:
                reason = 'hip_speed_limit'
        terminated = reason is not None
        truncated = self.steps >= self.max_steps and not terminated
        yaw = self._yaw()
        self.yaw += (yaw - self.start_yaw - self.yaw + np.pi) % (2*np.pi) - np.pi   # unwrapped, since reset
        heading_error = self.yaw-command_heading
        motion_terms, motion_info, target_roll = self._motion_objective(roll)
        upright = np.exp(-(pitch*pitch + (roll-target_roll)**2)/(0.15**2))
        angular_rate_cost=float(np.dot(velocity[:2],velocity[:2]))
        if self.policy_spec.get('leg_motion'):
            body_rate=self.data.xmat[self.base].reshape(3,3).T @ velocity[:3]
            difference=(self.motion_offset[1]-self.motion_offset[0])/self.policy_spec['wheel_track_m']
            target_rate=(self.motion_velocity[1]-self.motion_velocity[0])/self.policy_spec['wheel_track_m']/(1.+difference*difference)
            angular_rate_cost=float((body_rate[0]-target_rate)**2+body_rate[1]**2)
        reward = (1 + 2*upright - 20.0*np.dot(reward_velocity_error, reward_velocity_error)
                  -0.03*angular_rate_cost -2.0*(velocity[2]-command_yaw_rate)**2 -0.01*np.dot(action, action)
                  -self.action_rate_penalty*np.dot(action-previous_action, action-previous_action)
                  -self.drift_penalty*drift*drift
                  -self.heading_penalty*heading_error*heading_error)
        if self.hip_action_rate_penalty is not None:
            hip_change_sq = np.dot(action[2:]-previous_action[2:], action[2:]-previous_action[2:])
            reward += (self.action_rate_penalty-self.hip_action_rate_penalty)*hip_change_sq
        stationary_terms = self._stationary_reward(drift, np.linalg.norm(velocity_error), terminated)
        if parking_active:
            stationary_terms['stillness'] = 0.  # Replaced by position-and-speed hold reward.
        reward += sum(stationary_terms.values())
        tracking_terms=self._tracking_reward(np.linalg.norm(reward_velocity_error),velocity[2]-command_yaw_rate,heading_error)
        reward += sum(tracking_terms.values())
        forward_speed = float(np.dot(velocity[3:5], direction))
        response_error = float(reward_velocity_error @ direction)
        response_reward = (-self.response_reward_weight*response_error**2/(.02**2+response_error**2)
                           if self.steps <= self.response_until_step else 0.)
        reward += response_reward
        reward += sum(parking_terms.values())
        reward += sum(motion_terms.values())
        if self.legs:
            pose = ((self.data.qpos[self.qidx[:4]] - self.hip_zero) / .1
                    if self.direct_torque else action[2:])
            reward -= self.hip_pose_penalty*float(np.dot(pose, pose))
        if terminated:
            reward -= 10
        self._finished = terminated or truncated
        displacement = self.data.xpos[self.base, :2] - self.start_xy
        encoder_travel = self.radius*self.wheel_forward_signs*self.observed_wheel_travel_rad
        tracking_displacement = self.data.xpos[self.base, :2] - target_xy
        self.body_forward_distance += float(velocity[3:5] @ np.array([np.cos(yaw),np.sin(yaw)]))*self.dt
        info = {"tracking_error_forward_left_m": [float(tracking_displacement @ self.start_forward),
                                                   float(tracking_displacement @ self.start_left)],
                "tracking_speed_error_m_s": float(np.linalg.norm(velocity_error)),
                "command_velocity_m_s": self.command_velocity, "command_position_m": self.command_position,
                "filtered_command_velocity_m_s": command_speed,
                "body_command_forward_speed_m_s": forward_speed,
                "response_reward": response_reward,
                "parking_reward_active": bool(parking_active),
                "parking_reference_velocity_xy_m_s": parking_reference.tolist(),
                "parking_reward_terms": {k:float(v) for k,v in parking_terms.items()},
                "command_yaw_rate_rad_s": command_yaw_rate, "command_heading_rad": command_heading,
                "command_xy_m": target_delta.tolist(),
                "odometry_xy_m": self.heading_tracker.odometry_xy.tolist() if self.length_control else [0.,0.],
                "base_forward_path_m": self.body_forward_distance,
                "tracking_reward_terms":tracking_terms,
                "heading_error_deg": float(np.rad2deg(heading_error)),
                "yaw_rate_error_rad_s": float(velocity[2]-command_yaw_rate),
                "tracking_error_m": drift, "reason": reason or ("time_limit" if truncated else "running"),
                "pitch_deg": float(np.rad2deg(pitch)), "roll_deg": float(np.rad2deg(roll)),
                "drift_m": drift, "speed_m_s": float(np.linalg.norm(velocity[3:5])),
                "displacement_forward_left_m": [float(displacement @ self.start_forward),
                                                  float(displacement @ self.start_left)],
                "velocity_forward_left_m_s": [float(velocity[3:5] @ self.start_forward),
                                                float(velocity[3:5] @ self.start_left)],
                "encoder_forward_travel_right_left_m": encoder_travel.tolist(),
                "encoder_forward_signs": self.wheel_forward_signs.tolist(),
                "stationary_reward_terms": stationary_terms,
                "yaw_deg": float(np.rad2deg(yaw)), "heading_deg": float(np.rad2deg(self.yaw)),
                "yaw_rate_rad_s": float(velocity[2]),
                "wheel_torque_nm": torques.tolist(), "applied_wheel_torque_nm": self.previous_torque.tolist(),
                "motor_wheel_torque_nm": self.data.ctrl[4:].tolist(),
                "hip_target_offset_rad": (np.zeros(4) if self.direct_torque else self.hip_target - self.hip_zero).tolist(),
                "hip_torque_nm": self.data.ctrl[:4].tolist(),
                "hip_position_offset_rad": (self.data.qpos[self.qidx[:4]] - self.hip_zero).tolist(),
                "hip_velocity_rad_s": self.data.qvel[self.vidx[:4]].tolist(),
                "base_height_change_m": float(self.data.xpos[self.base, 2]) - self.start_height,"peak_hip_torque_nm": actual_peak_hips,
                "closure_gap_mm": float(max(gaps)*1000),
                "wheel_velocity_rad_s": self.data.qvel[self.vidx[4:]].tolist(),
                "wheel_stuck": None if self.friction is None else self.friction.stuck.tolist(),
                "wheel_breakaways": breakaways,
                "success": bool(truncated), "elapsed_seconds": self.steps*self.dt}
        info.update(motion_info)
        if self.render_mode == "human":
            self.render()
        return obs, float(reward), terminated, truncated, info

    def _motion_objective(self, roll):
        if not self.policy_spec.get('leg_motion'):
            return {}, {}, 0.
        from robot_interface.leg_motion import reference_roll, CONTRACT
        rotation = self.data.xmat[self.base].reshape(3,3)
        actual = []
        for side in range(2):
            center = np.mean(self.data.xanchor[self.joints[2*side:2*side+2]],axis=0)
            vector = rotation.T @ (self.data.xanchor[self.joints[4+side]]-center)
            actual.append(float(np.linalg.norm(vector[[0,2]])))
        desired = np.asarray(self.policy_spec['leg_geometry']['nominal_length_m'])+self.motion_offset
        target_roll = reference_roll(self.motion_offset,self.policy_spec)
        error = np.asarray(actual)-desired
        contacts=set()
        for contact in self.data.contact:
            pair={int(contact.geom1),int(contact.geom2)}
            if self.ground in pair and contact.dist <= 1e-5:
                contacts.update(pair.intersection(self.wheels))
        terms = {'leg_tracking':self.motion_tracking_weight*float(np.exp(-np.mean((error/.0015)**2))),
                 'roll_tracking':self.motion_roll_weight*float(np.exp(-((roll-target_roll)/.025)**2))}
        at = (self.heading_tracker.motion_elapsed_s-self.heading_tracker.motion_origin_s
              -CONTRACT['start_s'])
        active = self.motion_program['mode'] != 'off' and 0 < at < self.motion_program['duration_s']
        if self.heading_tracker.motion_cancelled_at_s is not None:
            active = active and self.heading_tracker.motion_elapsed_s < self.heading_tracker.motion_cancelled_at_s+CONTRACT['ramp_s']
        return terms, {'leg_motion_mode':self.motion_program['mode'], 'leg_motion_active':bool(active),
            'leg_motion_amplitude_m':self.motion_program.get('amplitude_m',0.),
            'leg_reference_offset_m':self.motion_offset.tolist(),
            'leg_reference_velocity_m_s':self.motion_velocity.tolist(),
            'leg_actual_length_m':actual, 'leg_desired_length_m':desired.tolist(),
            'leg_tracking_error_m':error.tolist(), 'target_roll_rad':target_roll,
            'both_wheels_in_contact':len(contacts)==2,
            'roll_tracking_error_rad':float(roll-target_roll), 'motion_reward_terms':terms}, target_roll

    def render(self):
        if self.render_mode == "human":
            if self.viewer is None:
                import mujoco.viewer as api
                self.viewer = api.launch_passive(self.model, self.data)
                self.viewer.cam.distance = self.camera_distance
                self.viewer.cam.azimuth = 135
                self.viewer.cam.elevation = -18
                self.viewer.opt.geomgroup[2] = 0
            self.viewer.cam.lookat[:] = self.data.xpos[self.base]
            if self.camera_fixed_height:
                self.viewer.cam.lookat[2] = self.start_height
            self.viewer.sync()
            remaining = self._wall + self.steps*self.dt - time.perf_counter()
            if remaining > 0:
                time.sleep(min(remaining, self.dt))
        elif self.render_mode == "rgb_array":
            if self.renderer is None:
                self.renderer = mujoco.Renderer(self.model, height=480, width=640)
            camera = mujoco.MjvCamera()
            camera.lookat[:] = self.data.xpos[self.base]
            if self.camera_fixed_height:
                camera.lookat[2] = self.start_height
            camera.distance = self.camera_distance
            camera.azimuth = 135
            camera.elevation = -18
            option = mujoco.MjvOption()
            option.geomgroup[2] = 0
            self.renderer.update_scene(self.data, camera=camera, scene_option=option)
            return self.renderer.render()

    def close(self):
        if self.viewer is not None:
            self.viewer.close()
            self.viewer = None
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None
