"""Full 3D MuJoCo balance task; policy commands only the two wheel torques."""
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
from robot_interface.observation import (GYRO_SCHEMAS, HEADING_SCHEMAS, LEGS_SCHEMA, MOTOR_SCHEMAS, HeadingTracker,
                                         action_size, action_to_command, action_to_torque, build_observation,
                                         load_spec, observation_size, state_from_mujoco)

PROJECT = Path(__file__).resolve().parents[1]
DEFAULT_MODEL = PROJECT / "模型" / "local_mveopfa7_g1s23n_mjcf_stl" / "robot.ground-scene.xml"
DEFAULT_SPEC = PROJECT / "robot_interface" / "policy_spec_v4_heading.json"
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
                 action_rate_penalty=0.02, hip_pose_penalty=0.2):
        super().__init__()
        if render_mode not in (None, "human", "rgb_array"):
            raise ValueError("Unknown render mode")
        self.render_mode = render_mode
        self.model_path = Path(model_path).resolve()
        self.policy_spec = load_spec(spec_path)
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
        self.friction = None if wheel_friction == "none" else WheelFriction(self.model, wheel_friction)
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
        # Defaults reproduce the pre-V4 reward; train.py raises both once heading/travel are observed.
        self.heading_penalty, self.drift_penalty = float(heading_penalty), float(drift_penalty)
        self.action_rate_penalty = float(action_rate_penalty)
        # V5 legs: the policy also sets the four hip PD targets (offsets from hip_zero_rad, normalized
        # actions 2..5). -k*|a_hip|^2 keeps the legs near the calibrated stance unless they help.
        self.legs = self.policy_spec['observation_schema'] == LEGS_SCHEMA
        self.hip_pose_penalty = float(hip_pose_penalty)
        self.hip_zero = np.asarray(self.policy_spec["hip_zero_rad"], float)
        self.heading_tracker = HeadingTracker() if self.policy_spec['observation_schema'] in HEADING_SCHEMAS else None
        self.obs_size = observation_size(self.policy_spec)
        self.observation_space = spaces.Box(-10, 10, shape=(self.obs_size,), dtype=np.float32)
        self.action_space = spaces.Box(-1, 1, shape=(action_size(self.policy_spec),), dtype=np.float32)
        self.base = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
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
        self.pending = []   # [(apply_time_ms, wheel torque, hip target)]
        self.steps = 0
        self.viewer = None
        self.renderer = None
        self.start_xy = np.zeros(2)
        self._wall = 0
        self._finished = False
        assert self.model.nu == 6
        np.testing.assert_allclose(self.model.actuator_ctrlrange[:, 1], [3.5]*4 + [2.8]*2)

    def _obs(self):
        state = state_from_mujoco(self.model, self.data, self.previous_torque, self.steps)
        if self.policy_spec['observation_schema'] not in GYRO_SCHEMAS:
            # Historical checkpoints expect inertial-frame gyro despite the old
            # field name. Keep offline replay faithful; hardware RUN requires V3.
            legacy_velocity = np.zeros(6)
            mujoco.mj_objectVelocity(self.model, self.data, mujoco.mjtObj.mjOBJ_BODY,
                                    self.base, legacy_velocity, 1)
            state['gyro_body_rad_s'] = legacy_velocity[:3].tolist()
        if self.heading_tracker is not None:
            state = self.heading_tracker(state)
        if self.legs:
            # The host knows what it sent last; the MC02 does not echo hip targets.
            state["previous_hip_target_offset_rad"] = (self.previous_action[2:] *
                                                       float(self.policy_spec["hip_offset_scale_rad"])).tolist()
        return build_observation(state, self.policy_spec)[0]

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
        self.data.ctrl[:] = 0
        self.data.qfrc_applied[:] = 0
        if self.friction is not None:
            self.friction.reset(self.np_random)
        self.previous_torque[:] = 0
        self.previous_action[:] = 0
        self.applied_torque = np.zeros(2)
        self.mcu_torque = np.zeros(2)
        self.hip_target = self.hip_zero.copy()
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
        self.steps = 0
        self._finished = False
        mujoco.mj_forward(self.model, self.data)
        self.start_xy = self.data.xpos[self.base, :2].copy()
        self.start_yaw = self._yaw()
        self.start_height = float(self.data.xpos[self.base, 2])
        self.yaw = 0.0
        if self.heading_tracker is not None:
            self.heading_tracker.reset()
        self._wall = time.perf_counter()
        return self._obs(), {"initial_pitch_deg": float(np.rad2deg(pitch))}

    def step(self, action):
        if self._finished:
            raise RuntimeError("Call reset after episode termination")
        action = np.asarray(action, dtype=np.float32)
        if action.shape != self.action_space.shape or not np.isfinite(action).all():
            raise ValueError(f"Expected {self.action_space.shape[0]} finite normalized actions")
        action = np.clip(action, -1, 1)
        previous_action = self.previous_action.copy()
        self.previous_action[:] = action
        if self.legs:
            torques, hip_offset = action_to_command(action[None, :], self.policy_spec)
            hip = self.hip_zero + hip_offset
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
            self.data.ctrl[:4] = np.clip(-50*(self.data.qpos[self.qidx[:4]] - self.hip_target)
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
        pitch, roll, velocity = self._kinematics()
        drift = float(np.linalg.norm(self.data.xpos[self.base, :2] - self.start_xy))
        gaps = [np.linalg.norm(self.data.site_xpos[int(self.model.eq_obj1id[i])] - self.data.site_xpos[int(self.model.eq_obj2id[i])]) for i in range(self.model.neq)]
        reason = None
        if body_contact:
            reason = "nonwheel_ground_contact"
        elif max(abs(pitch), abs(roll)) > np.deg2rad(20):
            reason = "tilt_limit"
        elif drift > 1.0:
            reason = "travel_limit"
        elif np.max(np.abs(self.data.qvel[self.vidx[4:]])) > 100:
            reason = "wheel_speed_limit"
        elif max(gaps) > 0.005:
            reason = "closure_error"
        terminated = reason is not None
        truncated = self.steps >= self.max_steps and not terminated
        yaw = self._yaw()
        self.yaw += (yaw - self.start_yaw - self.yaw + np.pi) % (2*np.pi) - np.pi   # unwrapped, since reset
        upright = np.exp(-(pitch*pitch + roll*roll)/(0.15**2))
        reward = (1 + 2*upright - 20.0*np.dot(velocity[3:5], velocity[3:5])
                  -0.03*np.dot(velocity[:2], velocity[:2]) -2.0*velocity[2]**2 -0.01*np.dot(action, action)
                  -self.action_rate_penalty*np.dot(action-previous_action, action-previous_action)
                  -self.drift_penalty*drift*drift
                  -self.heading_penalty*self.yaw*self.yaw)
        if self.legs:
            reward -= self.hip_pose_penalty*float(np.dot(action[2:], action[2:]))
        if terminated:
            reward -= 10
        self._finished = terminated or truncated
        info = {"reason": reason or ("time_limit" if truncated else "running"),
                "pitch_deg": float(np.rad2deg(pitch)), "roll_deg": float(np.rad2deg(roll)),
                "drift_m": drift, "speed_m_s": float(np.linalg.norm(velocity[3:5])),
                "yaw_deg": float(np.rad2deg(yaw)), "heading_deg": float(np.rad2deg(self.yaw)),
                "yaw_rate_rad_s": float(velocity[2]),
                "wheel_torque_nm": torques.tolist(), "applied_wheel_torque_nm": self.previous_torque.tolist(),
                "motor_wheel_torque_nm": self.data.ctrl[4:].tolist(),
                "hip_target_offset_rad": (self.hip_target - self.hip_zero).tolist(),
                "base_height_change_m": float(self.data.xpos[self.base, 2]) - self.start_height,"peak_hip_torque_nm": actual_peak_hips,
                "closure_gap_mm": float(max(gaps)*1000),
                "wheel_velocity_rad_s": self.data.qvel[self.vidx[4:]].tolist(),
                "wheel_stuck": None if self.friction is None else self.friction.stuck.tolist(),
                "wheel_breakaways": breakaways,
                "success": bool(truncated), "elapsed_seconds": self.steps*self.dt}
        if self.render_mode == "human":
            self.render()
        return self._obs(), float(reward), terminated, truncated, info

    def render(self):
        if self.render_mode == "human":
            if self.viewer is None:
                import mujoco.viewer as api
                self.viewer = api.launch_passive(self.model, self.data)
                self.viewer.cam.distance = 0.8
                self.viewer.cam.azimuth = 135
                self.viewer.cam.elevation = -18
                self.viewer.opt.geomgroup[2] = 0
            self.viewer.cam.lookat[:] = self.data.xpos[self.base]
            self.viewer.sync()
            remaining = self._wall + self.steps*self.dt - time.perf_counter()
            if remaining > 0:
                time.sleep(min(remaining, self.dt))
        elif self.render_mode == "rgb_array":
            if self.renderer is None:
                self.renderer = mujoco.Renderer(self.model, height=480, width=640)
            camera = mujoco.MjvCamera()
            camera.lookat[:] = self.data.xpos[self.base]
            camera.distance = 0.8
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
