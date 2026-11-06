"""Train a real two-wheel PPO policy in the team's 3D wheel-legged model."""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path
import shutil
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.monitor import Monitor
from stable_baselines3.common.vec_env import SubprocVecEnv, DummyVecEnv

from .env import DELAY_PARAMS, DEFAULT_MODEL, DEFAULT_SPEC, PROJECT, WheelLegBalanceEnv
from robot_interface.observation import action_size, load_spec, observation_size

LEGS_SPEC = PROJECT / "robot_interface" / "policy_spec_v5_legs.json"
from .evaluate import evaluate
from .wheel_friction import DEFAULT_PARAMS as FRICTION_PARAMS, FRICTION_SOLIMP, FRICTION_SOLREF, RANDOM_SCALE


def factory(model_path, spec_path, rank, log_dir, env_kwargs):
    def create():
        return Monitor(WheelLegBalanceEnv(model_path=model_path, spec_path=spec_path, **env_kwargs),
                       str(Path(log_dir)/f"worker-{rank}.monitor.csv"))
    return create


class EvaluationCallback(BaseCallback):
    def __init__(self, run, eval_kwargs, interval=65536):
        super().__init__()
        self.run = run
        self.eval_kwargs = eval_kwargs
        self.interval = interval
        self.next_at = interval
        self.best = (-float("inf"),)*4
        self.history = []
        self.started = time.perf_counter()

    def _on_step(self):
        if self.num_timesteps < self.next_at:
            return True
        self.next_at += self.interval
        r = evaluate(self.model, self.run/"model"/"robot.xml", self.run/"policy_spec.json", episodes=8, seed=20000,
                     **self.eval_kwargs)
        summary = {"timesteps": self.num_timesteps, "wall_seconds": time.perf_counter()-self.started,
                   **{k:v for k,v in r.items() if k != "trials"}}
        self.history.append(summary)
        self.model.save(self.run/"latest_model")
        key = (r["qualified_balance_rate"], r["horizon_success_rate"],
               -round(r["mean_torque_saturation_fraction"], 2), r["mean_return"])
        if key > self.best:
            self.best = key
            self.model.save(self.run/"best_model")
            (self.run/"best-validation.json").write_text(json.dumps(r, ensure_ascii=False, indent=2), encoding="utf-8")
            (self.run/"best-selection.json").write_text(json.dumps({"timesteps":self.num_timesteps,
                "selection_priority":["qualified_balance_rate", "horizon_success_rate",
                                      "-mean_torque_saturation_fraction (2 dp)", "mean_return"],
                "score":key}, indent=2), encoding="utf-8")
        (self.run/"training-history.json").write_text(json.dumps(self.history, ensure_ascii=False, indent=2), encoding="utf-8")
        print("EVALUATION " + json.dumps(summary, ensure_ascii=False), flush=True)
        return True


def warm_start(model, old, new_action_log_std=-3.0):
    """Copy a policy into a wider one. New input columns and new action outputs start at zero,
    so the initial deterministic behaviour is exactly the old policy (V5: hips held at the
    stance targets). New action dims start at `new_action_log_std`: with the 2026-11-06 baseline,
    hip exploration noise std 0.135 (log -2) tipped 6/8 episodes over, 0.05 (log -3) none."""
    new_state = model.policy.state_dict()
    for key, value in old.policy.state_dict().items():
        target = new_state[key]
        if target.shape == value.shape:
            target.copy_(value)
        elif target.dim() == 2 and target.shape[0] == value.shape[0] and target.shape[1] > value.shape[1]:
            target.zero_()                                   # wider input
            target[:, :value.shape[1]] = value
        elif key.startswith("action_net.") and target.shape[0] > value.shape[0] and target.shape[1:] == value.shape[1:]:
            target.zero_()                                   # more actions: new rows output 0
            target[:value.shape[0]] = value
        elif key == "log_std" and target.shape[0] > value.shape[0]:
            target[:value.shape[0]] = value
            target[value.shape[0]:] = new_action_log_std
        else:
            raise ValueError(f"Cannot warm-start {key}: {tuple(value.shape)} -> {tuple(target.shape)}")
    model.policy.load_state_dict(new_state)
    print(f"Warm start: {old.observation_space.shape[0]} -> {model.observation_space.shape[0]} inputs, "
          f"{old.action_space.shape[0]} -> {model.action_space.shape[0]} actions; new columns/outputs zero",
          flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--steps", type=int, default=524288)
    p.add_argument("--envs", type=int, default=8)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--resume", type=Path)
    p.add_argument("--learning-rate", type=float, default=1e-4)
    p.add_argument("--run-dir", type=Path)
    p.add_argument("--wheel-friction", choices=("none", "measured", "random"), default="random",
                   help="Training wheel friction (2026-11-05 bench data); random = per-episode +-25%% scaling")
    p.add_argument("--eval-friction", choices=("none", "measured", "random"), default="measured")
    p.add_argument("--wheel-torque-cap", type=float, default=0.8,
                   help="Clip wheel torque like the hardware ground mode; policy action scale stays 2.8 N*m")
    p.add_argument("--wheel-armature", type=float, default=0.0044,
                   help="Wheel reflected rotor inertia kg*m^2; 0.0044 + CAD wheel ~= 0.0045 from 2026-11-05 bench data")
    p.add_argument("--control-delay", choices=("none", "measured"), default="measured",
                   help="Sample->torque delay drawn from hardware RUN logs (median 16 ms + 1 ms)")
    p.add_argument("--heading-penalty", type=float, default=1.0,
                   help="Reward -k*heading^2 (rad, since episode start); needs the V4 heading observation")
    p.add_argument("--drift-penalty", type=float, default=1.0,
                   help="Reward -k*drift^2 (m); pre-V4 runs used 0.05")
    # 2026-11-06 hardware: 7 Hz limit cycle, torque at the 0.8 cap 56% of the time. In sim the
    # heading-v4 policy shows the same at +8..10 ms extra delay (and torque gain ~1.25).
    p.add_argument("--extra-delay-ms", type=int, nargs=2, default=(0, 15), metavar=("LO", "HI"),
                   help="Per-episode extra motor-side delay after the MC02 applies the command (ms)")
    p.add_argument("--wheel-torque-gain", type=float, nargs=2, default=(0.8, 1.25), metavar=("LO", "HI"),
                   help="Per-episode per-wheel actual/commanded torque ratio")
    p.add_argument("--wheel-backlash-deg", type=float, nargs=2, default=(0.0, 1.5), metavar=("LO", "HI"),
                   help="Per-episode per-wheel gearbox backlash, output side (deg)")
    p.add_argument("--action-rate-penalty", type=float, default=2.0,
                   help="Reward -k*|a_t - a_(t-1)|^2 on normalized actions; runs before 20261107 used 0.02")
    p.add_argument("--legs", action="store_true",
                   help="V5: the policy also commands the four hip PD targets (6 actions, 25 inputs); simulation only")
    p.add_argument("--hip-pose-penalty", type=float, default=0.2,
                   help="V5 reward -k*|a_hip|^2 on the normalized hip target offsets")
    p.add_argument("--new-action-log-std", type=float, default=-3.0,
                   help="Warm start: initial log_std of action dims the resumed checkpoint did not have (V5 hips)")
    args = p.parse_args()
    spec_file = LEGS_SPEC if args.legs else DEFAULT_SPEC
    spec = load_spec(spec_file)
    if args.steps <= 0 or not 1 <= args.envs <= 16:
        p.error("--steps must be positive and --envs between 1 and 16")
    if not np.isfinite(args.learning_rate) or args.learning_rate <= 0:
        p.error("--learning-rate must be finite and positive")
    if not 0 < args.wheel_torque_cap <= 2.8:
        p.error("--wheel-torque-cap must be in (0, 2.8]")
    common = {"wheel_torque_cap_nm": args.wheel_torque_cap, "wheel_armature": args.wheel_armature,
              "control_delay": args.control_delay, "heading_penalty": args.heading_penalty,
              "drift_penalty": args.drift_penalty, "extra_delay_ms": tuple(args.extra_delay_ms),
              "wheel_torque_gain": tuple(args.wheel_torque_gain), "wheel_backlash_deg": tuple(args.wheel_backlash_deg),
              "action_rate_penalty": args.action_rate_penalty, "hip_pose_penalty": args.hip_pose_penalty}
    # Validation draws from the same actuator ranges (fixed seeds), so best_model is chosen for robustness.
    env_kwargs = {"wheel_friction": args.wheel_friction, **common}
    eval_kwargs = {"wheel_friction": args.eval_friction, **common}
    torch.set_num_threads(1)
    run = args.run_dir or PROJECT / "outputs" / "wheelleg-ppo" / datetime.now().strftime("%Y%m%d-%H%M%S")
    run.mkdir(parents=True, exist_ok=False)
    (run/"model").mkdir()
    xml = DEFAULT_MODEL.read_text(encoding="utf-8")
    (run/"model"/"robot.xml").write_text(xml, encoding="utf-8")
    for mesh in ET.fromstring(xml).findall("./asset/mesh"):
        file = mesh.get("file")
        target = run/"model"/file
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(DEFAULT_MODEL.parent/file, target)
    shutil.copy2(spec_file, run/"policy_spec.json")
    # Preserve exact environment code for this experiment's provenance.
    shutil.copy2(Path(__file__).with_name("env.py"), run/"env-source.py")
    (run/"source"/"wheelleg_rl").mkdir(parents=True)
    (run/"source"/"robot_interface").mkdir()
    for file in [*Path(__file__).parent.glob("*.py"), FRICTION_PARAMS, DELAY_PARAMS]:
        shutil.copy2(file, run/"source"/"wheelleg_rl"/file.name)
    for file in (PROJECT/"robot_interface").glob("*.py"):
        shutil.copy2(file, run/"source"/"robot_interface"/file.name)
    config = {"seed": args.seed, "n_envs": args.envs, "requested_steps": args.steps,
              "model_sha256": hashlib.sha256(xml.encode()).hexdigest(),
              "policy_hz": 100, "physics_hz": 1000,
              "observation_dimensions": observation_size(spec), "action_dimensions": action_size(spec),
              "hip_pd": {"kp":50, "kd":.8}, "hip_targets": ("policy: hip_zero_rad + a[2:6]*%g rad" %
                  spec["hip_offset_scale_rad"]) if args.legs else "fixed hip_zero_rad",
              "hip_pose_penalty": args.hip_pose_penalty if args.legs else None,
              "new_action_log_std": args.new_action_log_std if args.resume else None,
              "wheel_action_scale_nm":2.8, "wheel_torque_cap_nm":args.wheel_torque_cap, "hip_torque_cap_nm":3.5,
              "wheel_armature_kg_m2":args.wheel_armature,
              "control_delay":{"mode":args.control_delay, "params":DELAY_PARAMS.name,
                               "params_sha256":hashlib.sha256(DELAY_PARAMS.read_bytes()).hexdigest()},
              "wheel_friction":{"train":args.wheel_friction, "eval":args.eval_friction,
                                "params":FRICTION_PARAMS.name,
                                "params_sha256":hashlib.sha256(FRICTION_PARAMS.read_bytes()).hexdigest(),
                                "random_scale":RANDOM_SCALE, "solref":FRICTION_SOLREF, "solimp":FRICTION_SOLIMP},
              "episode_seconds":10, "initial_pitch_range_deg":[-3,3],
              "reward_version":"balance_v4_heading", "yaw_rate_penalty":2.0,
              "heading_penalty":args.heading_penalty, "drift_penalty":args.drift_penalty,
              "action_rate_penalty":args.action_rate_penalty,
              "actuator_randomization":{"extra_delay_ms":args.extra_delay_ms,
                                        "wheel_torque_gain":args.wheel_torque_gain,
                                        "wheel_backlash_deg":args.wheel_backlash_deg},
              "observation_schema":spec["observation_schema"], "action_schema":spec["action_schema"],
              "horizontal_velocity_penalty":20.0, "learning_rate":args.learning_rate,
              "device":"cpu", "resume_checkpoint":str(args.resume) if args.resume else None,
              "source_env_sha256":hashlib.sha256(Path(__file__).with_name("env.py").read_bytes()).hexdigest()}
    (run/"config.json").write_text(json.dumps(config, indent=2), encoding="utf-8")
    (PROJECT/"outputs"/"wheelleg-ppo"/"latest-run.txt").write_text(str(run.resolve()), encoding="utf-8")
    model_path, spec_path = run/"model"/"robot.xml", run/"policy_spec.json"
    baseline = evaluate(None, model_path, spec_path, episodes=20, **eval_kwargs)
    (run/"zero-torque-baseline.json").write_text(json.dumps(baseline, ensure_ascii=False, indent=2), encoding="utf-8")
    funcs = [factory(model_path, spec_path, i, run, env_kwargs) for i in range(args.envs)]
    env = SubprocVecEnv(funcs, start_method="spawn") if args.envs > 1 else DummyVecEnv(funcs)
    env.seed(args.seed)
    old = PPO.load(args.resume, device="cpu") if args.resume else None
    same_shape = old is not None and (old.observation_space.shape == env.observation_space.shape and
                                      old.action_space.shape == env.action_space.shape)
    if same_shape:
        model = PPO.load(args.resume, env=env, device="cpu", learning_rate=args.learning_rate,
                         tensorboard_log=str(PROJECT/"logs"/"wheelleg"))
    else:
        model = PPO("MlpPolicy", env, device="cpu", seed=args.seed, verbose=0,
                    learning_rate=args.learning_rate, n_steps=512, batch_size=256, n_epochs=10,
                    gamma=.995, gae_lambda=.95, clip_range=.2, ent_coef=0.0,
                    policy_kwargs={"net_arch":{"pi":[64,64],"vf":[64,64]}, "log_std_init":-2.0},
                    tensorboard_log=str(PROJECT/"logs"/"wheelleg"))
    if old is not None and not same_shape:
        warm_start(model, old, args.new_action_log_std)
    callback = EvaluationCallback(run, eval_kwargs)
    print(f"RUN_DIR {run}", flush=True)
    print(f"Training {args.steps} steps with {args.envs} CPU environments; "
          f"wheel friction {args.wheel_friction}, torque cap {args.wheel_torque_cap} N*m, "
          f"wheel armature {args.wheel_armature} kg*m^2, control delay {args.control_delay}; "
          f"{observation_size(spec)} inputs, {action_size(spec)} actions"
          f"{' (legs: hip PD targets)' if args.legs else ''}", flush=True)
    started = time.perf_counter()
    try:
        model.learn(total_timesteps=args.steps, callback=callback, tb_log_name=run.name,
                    reset_num_timesteps=True)
    except KeyboardInterrupt:
        print("Interrupted; saving current policy.", flush=True)
    finally:
        model.save(run/"final_model")
        if not (run/"best_model.zip").exists():
            model.save(run/"best_model")
        env.close()
    best = PPO.load(run/"best_model", device="cpu")
    result = evaluate(best, model_path, spec_path, episodes=30, seed=10000, **eval_kwargs)
    (run/"evaluation.json").write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    print("FINAL " + json.dumps({"run":str(run), "steps":model.num_timesteps,
                "training_wall_seconds":time.perf_counter()-started,
                **{k:v for k,v in result.items() if k != "trials"}}, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    main()
