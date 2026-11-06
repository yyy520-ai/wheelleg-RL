"""Bounded offline comparisons and a contact-initialization audit; no hardware."""
import hashlib
import json
import argparse
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from robot_interface.observation import load_spec
from robot_interface.policy_runtime import PolicyRuntime
from wheelleg_rl.env import WheelLegBalanceEnv

RUN = ROOT / "outputs/wheelleg-ppo/20261102-body-gyro-v3"
OUTPUT = ROOT / "outputs/robot-link/ground-speed-guard-comparison-20261102.json"


def forward_pair(value):
    return (float(value[1])-float(value[0]))/2


def state_values(env):
    pitch, roll, velocity = env._kinematics()
    wheels = env.data.qvel[env.vidx[4:]].copy()
    # Encoder-derived rolling speed proxy, not guaranteed chassis speed.
    return {"pitch_deg":float(np.rad2deg(pitch)), "roll_deg":float(np.rad2deg(roll)),
            "wheel_right_left_rad_s":wheels.tolist(),
            "common_wheel_speed_proxy_m_s":env.radius*forward_pair(wheels),
            "true_body_forward_speed_m_s":float(env.data.xmat[env.base].reshape(3,3)[:,0]@velocity[3:]),
            "true_horizontal_speed_m_s":float(np.linalg.norm(velocity[3:5]))}


def run_case(runtime, pitch, pitch_rate, mode, cap=2.8, speed_stop_rad_s=None,
             duration_s=4., settle_steps=0):
    env = WheelLegBalanceEnv(RUN / "model/robot.xml", RUN / "policy_spec.json", episode_seconds=duration_s)
    obs, _ = env.reset(seed=11, options={"pitch_deg":pitch,"roll_deg":0.,"pitch_rate_rad_s":pitch_rate})
    initial_reset = state_values(env)
    for _ in range(settle_steps):
        obs, _, terminated, truncated, info = env.step(np.zeros(2,dtype=np.float32))
        if terminated or truncated:
            raise RuntimeError("Zero-wheel settling did not complete: "+info["reason"])
    env.steps = 0
    env.start_xy = env.data.xpos[env.base,:2].copy()
    initial_control = state_values(env)
    contact_wheels = sorted({int(c.geom2) if c.geom1 == env.ground else int(c.geom1)
                             for c in env.data.contact if c.dist <= 0 and
                             (c.geom1 == env.ground or c.geom2 == env.ground)
                             and (c.geom1 in env.wheels or c.geom2 in env.wheels)})
    peak = {"abs_pitch_deg":0.,"abs_common_speed_proxy_m_s":0.,"true_horizontal_speed_m_s":0.,
            "abs_wheel_rad_s":0.,"raw_torque_nm":0.,"applied_torque_nm":0.}
    cap_steps = soft_steps = 0
    first_cap = first_soft = None
    samples = []
    reason = "unknown"
    try:
        while True:
            current = {"time_s":env.steps*env.dt, **state_values(env)}
            peak["abs_pitch_deg"] = max(peak["abs_pitch_deg"],abs(current["pitch_deg"]))
            peak["abs_common_speed_proxy_m_s"] = max(peak["abs_common_speed_proxy_m_s"],abs(current["common_wheel_speed_proxy_m_s"]))
            peak["true_horizontal_speed_m_s"] = max(peak["true_horizontal_speed_m_s"],current["true_horizontal_speed_m_s"])
            peak["abs_wheel_rad_s"] = max(peak["abs_wheel_rad_s"],max(map(abs,current["wheel_right_left_rad_s"])))
            if env.steps % 20 == 0:
                samples.append(current)
            if speed_stop_rad_s is not None and peak["abs_wheel_rad_s"] >= speed_stop_rad_s:
                reason = "speed_guard_stop"
                break
            _, raw_torque = runtime.infer(obs[None,:])
            applied = np.clip(raw_torque,-cap,cap).astype(np.float32)
            cap_active = bool(np.any(np.abs(raw_torque)>cap))
            if cap_active:
                cap_steps += 1
                if first_cap is None:
                    first_cap = {**current,"raw_torque_nm":raw_torque.tolist()}
            if mode == "soft_acceleration_limiter":
                v = current["common_wheel_speed_proxy_m_s"]
                common_torque = forward_pair(applied)
                if v*common_torque > 0 and abs(v) > .30:
                    factor = float(np.clip((.45-abs(v))/.15,0,1))
                    differential = float(np.mean(applied))
                    applied = np.array([differential-factor*common_torque,
                                        differential+factor*common_torque],dtype=np.float32)
                    soft_steps += 1
                    if first_soft is None:
                        first_soft = {**current,"factor":factor,"raw_torque_nm":raw_torque.tolist(),
                                      "applied_torque_nm":applied.tolist()}
            peak["raw_torque_nm"] = max(peak["raw_torque_nm"],float(np.abs(raw_torque).max()))
            peak["applied_torque_nm"] = max(peak["applied_torque_nm"],float(np.abs(applied).max()))
            obs, _, terminated, truncated, info = env.step(applied/2.8)
            if terminated or truncated:
                reason = info["reason"]
                # Retain final state even though the usual next iteration is skipped.
                final_values = state_values(env)
                peak["abs_pitch_deg"] = max(peak["abs_pitch_deg"],abs(final_values["pitch_deg"]))
                peak["abs_common_speed_proxy_m_s"] = max(peak["abs_common_speed_proxy_m_s"],abs(final_values["common_wheel_speed_proxy_m_s"]))
                peak["true_horizontal_speed_m_s"] = max(peak["true_horizontal_speed_m_s"],final_values["true_horizontal_speed_m_s"])
                peak["abs_wheel_rad_s"] = max(peak["abs_wheel_rad_s"],max(map(abs,final_values["wheel_right_left_rad_s"])))
                break
        final = {"time_s":env.steps*env.dt,**state_values(env)}
        return {"initial_pitch_deg":pitch,"initial_pitch_rate_rad_s":pitch_rate,"mode":mode,
                "torque_cap_nm":cap,"speed_stop_rad_s":speed_stop_rad_s,
                "duration_s":env.steps*env.dt,"terminal_reason":reason,
                "completed_requested_duration":reason == "time_limit","requested_duration_s":duration_s,
                "initialization":{"zero_wheel_pd_settling_s":settle_steps*env.dt,
                                  "reset_state":initial_reset,"control_start_state":initial_control,
                                  "wheels_in_ground_contact_at_control_start":len(contact_wheels)},
                "peak":peak,"final":final,
                "cap_active_steps":cap_steps,"soft_active_steps":soft_steps,
                "first_cap":first_cap,"first_soft":first_soft,"samples_5hz":samples,
                "stop_continuation_simulated":False}
    finally:
        env.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--settled-audit",action="store_true")
    args = parser.parse_args()
    spec = load_spec(RUN / "policy_spec.json")
    runtime = PolicyRuntime(RUN / "deployment/policy.onnx",spec)
    env = WheelLegBalanceEnv(RUN / "model/robot.xml",RUN / "policy_spec.json")
    env.reset(seed=11,options={"pitch_deg":0.,"roll_deg":0.,"pitch_rate_rad_s":0.})
    radius = env.radius
    model_contract = {
        "wheel_radius_m":radius,"proxy_speed_formula":"radius*(omega_left-omega_right)/2",
        "common_angular_speed_at_0_3_m_s_rad_s":.3/radius,
        "proxy_speed_at_6_rad_s_m_s":6*radius,
        "wheel_axes_world_right_left":[(env.data.xmat[env.model.jnt_bodyid[j]].reshape(3,3)@env.model.jnt_axis[j]).tolist() for j in env.joints[4:]],
        "wheel_dof_damping":env.model.dof_damping[env.vidx[4:]].tolist(),
        "wheel_dof_frictionloss":env.model.dof_frictionloss[env.vidx[4:]].tolist(),
        "hip_pd":"kp=50, kd=0.8, cap=3.5 Nm unchanged",
        "slew_limiter_used":False,"policy_hz":100,"physics_hz":1000,
    }
    env.close()
    if args.settled_audit:
        results = []
        for pitch in (3.,-3.):
            results.append(run_case(runtime,pitch,0.,"settled_original_policy",
                                    duration_s=3.,settle_steps=10))
            results.append(run_case(runtime,pitch,0.,"settled_guard6_cap0_8",.8,6.,
                                    duration_s=3.,settle_steps=10))
        output = {"model_contract":model_contract,"results":results,
                  "reason_for_followup":"Default env reset starts wheel bottoms 1mm above ground. The original guard comparisons terminated on the first free-flight wheel-speed transient; they do not evaluate grounded recovery.",
                  "initialization":"100ms existing four-joint PD with zero wheel torque, then policy/control comparison; actual starting state and contact count are recorded.",
                  "findings":[
                      "Both native settled trajectories finish 3 seconds, but the 6 rad/s guard terminates both after the first 10 ms; the guarded controller has NOT passed closed-loop recovery.",
                      "Native raw torque remains below 0.8 Nm in both trajectories, so caps 0.8/1.2/2.8 alone would leave those recorded nominal trajectories unchanged.",
                      "Even with both wheels touching at policy start, wheel angular speed greatly exceeds chassis rolling speed during recovery. Encoder-derived speed must not be presented as a chassis speed guarantee.",
                      "The 100 ms settling interval changes pitch from nominal +/-3 degrees to approximately +5.18/-4.94 degrees. These are not exact +/-3 degree static starts.",
                      "The initial soft-limiter comparison did not reach a valid comparison interval; this study does not establish a useful soft-limiter design."],
                  "limits":["Four 3-second nominal simulations only, no hardware conclusion.",
                            "Zero wheel damping/frictionloss differs from measured hardware breakaway resistance.",
                            "Speed guard terminates the observation; no post-STOP balance claim."],
                  "hardware_opened":False,"training_performed":False}
        destination = OUTPUT.with_name("ground-speed-guard-settled-audit-20261102.json")
        destination.write_text(json.dumps(output,ensure_ascii=False,indent=2,allow_nan=False)+"\n",encoding="utf-8")
        for result in results:
            print(json.dumps({k:v for k,v in result.items() if k not in ("samples_5hz","first_cap","first_soft")},ensure_ascii=False))
        print("OUTPUT",destination)
        return
    results = []
    for mode, stop in (("original_policy",None),
                       ("soft_acceleration_limiter",.6/radius),
                       ("speed_stop_only",.6/radius)):
        results.append(run_case(runtime,6.,.7,mode,speed_stop_rad_s=stop))
    for pitch in (3.,-3.):
        for cap in (.8,1.2,2.8):
            results.append(run_case(runtime,pitch,0.,"ground_trial_speed_stop_only",cap,6.))
    output = {
        "model_contract":model_contract,
        "hashes":{name:hashlib.sha256((RUN/name).read_bytes()).hexdigest() for name in
                  ("model/robot.xml","deployment/policy.onnx","policy_spec.json")},
        "soft_candidate":"Only common torque with the same sign as encoder common speed is scaled from 1 at |v|=.30 to 0 at .45 m/s; opposite torque and differential component preserved; independent per-wheel |omega|=.60/radius STOP.",
        "initialization_warning":"Default reset puts wheel bottoms 1mm above ground. All these immediate-reset comparisons stopped after 10ms during the initial wheel-speed transient and are not evidence of grounded speed-limiter behavior. See the separate settled audit.",
        "small_disturbance_candidate":"Unmodified policy except symmetric per-wheel torque cap .8/1.2/2.8 Nm and independent per-wheel |omega|>=6 rad/s STOP; no slew.",
        "results":results,
        "limits":[
            "Nine short nominal-model rollouts only, not hardware validation or robust stability evidence.",
            "Encoder speed is a rolling proxy, not measured chassis velocity; slip, body rotation and airborne motion break direct equivalence.",
            "At speed STOP the rollout ends. Physical STOP can remove support torque; a protected trial needs physical support.",
            "No torque/current/friction identification from hardware is incorporated by these comparisons.",
        ],
        "hardware_opened":False,"training_performed":False,
    }
    OUTPUT.write_text(json.dumps(output,ensure_ascii=False,indent=2,allow_nan=False)+"\n",encoding="utf-8")
    print(json.dumps(model_contract,indent=2))
    for result in results:
        print(json.dumps({k:v for k,v in result.items() if k not in ("samples_5hz","first_cap","first_soft")},ensure_ascii=False))
    print("OUTPUT",OUTPUT)


if __name__ == "__main__":
    main()
