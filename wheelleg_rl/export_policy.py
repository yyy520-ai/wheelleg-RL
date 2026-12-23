"""Export the deterministic PPO actor and verify numerical/closed-loop ONNX equivalence."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil

import numpy as np
import onnx
import torch

from robot_interface.observation import (TORQUE_SCHEMA, LENGTH_SCHEMA, action_size,
                                         gyro_transform_digest, load_spec, observation_size)
from robot_interface.policy_runtime import PolicyRuntime
from .env import PROJECT, WheelLegBalanceEnv
from .evaluate import evaluate
from .run_config import project_release, resolve_run, simulation_kwargs
from .leg_policy import load_run_policy


class DeterministicActor(torch.nn.Module):
    def __init__(self, policy):
        super().__init__()
        self.policy = policy

    def forward(self, obs):
        return torch.clamp(self.policy._predict(obs, deterministic=True), -1, 1)


class OnnxAgent:
    def __init__(self, runtime):
        self.runtime = runtime

    def predict(self, obs, deterministic=True):
        action, _ = self.runtime.infer(np.asarray(obs, np.float32)[None, :])
        return action[0], None


def document_bundle(run, checkpoint="best_model.zip", target=None):
    run = Path(run).resolve()
    target = Path(target) if target is not None else run/"deployment"
    spec = load_spec(run/"policy_spec.json")
    n = observation_size(spec)
    config = json.loads((run/"config.json").read_text(encoding="utf-8"))
    manifest = {
        "source_run": str(run), "checkpoint": checkpoint,
        "checkpoint_sha256": hashlib.sha256((run/checkpoint).read_bytes()).hexdigest(),
        "onnx_sha256": hashlib.sha256((target/"policy.onnx").read_bytes()).hexdigest(),
        "input_shape": [1, n], "output_shape": [1, action_size(spec)], "dtype": "float32",
        "policy_hz": 100, "hip_pd_kp": spec.get('hip_pd',{}).get('kp',0),
        "hip_pd_kd": spec.get('hip_pd',{}).get('kd',0),
        "hardware_profile": spec['hardware_profile'], "run_pd_enabled": spec['hardware_profile']==9,
        "hip_torque_scale_nm": spec.get('hip_torque_scale_nm'),
        "hip_torque_limit_nm": 3.5, "wheel_action_scale_nm": spec["wheel_torque_scale_nm"],
        "wheel_torque_limit_nm": config.get("wheel_torque_cap_nm", spec["wheel_torque_scale_nm"]),
        "history_frames": spec.get("history_frames",1),
        "velocity_command": spec.get("velocity_command"),
        "yaw_command": spec.get("yaw_command"),
        "leg_motion": spec.get("leg_motion"),
        "hardware_tested": False,
        "simulation_only": True,
        "training_mode": config.get("training_mode"),
        "trainable_action_dimensions": config.get("trainable_action_dimensions"),
        "wheel_action_multiplier": config.get("wheel_action_multiplier"),
        "neural_command_skip": config.get("neural_command_skip", False),
        "simulation_grade": json.loads((target/'acceptance.json').read_text())['grade'],
        "episode_seconds": config.get("episode_seconds", 10),
        "qualification_drift_limit_m": config.get("qualification_drift_limit_m", .3),
    }
    (target/"manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run", nargs="?", help="Saved run; defaults to latest-length-run.txt")
    p.add_argument("--checkpoint", default="best_model.zip")
    p.add_argument("--output-dir", type=Path, help="Write a separate bundle and validation report here")
    p.add_argument("--validation-episodes", type=int, default=30)
    args = p.parse_args()
    if args.validation_episodes < 1:
        p.error('--validation-episodes must be positive')
    run = resolve_run(args.run)
    torch.set_num_threads(1)
    model = load_run_policy(run, args.checkpoint)
    spec = load_spec(run/"policy_spec.json")
    if spec['observation_schema'] not in (TORQUE_SCHEMA,LENGTH_SCHEMA):
        raise ValueError('Export requires profile-8 torque or profile-9 length/history contract')
    n = observation_size(spec)
    # Closed-loop check under the same simulated conditions the run was evaluated with.
    sim = simulation_kwargs(run, randomized='turn_recovery' in spec)
    model.policy.set_training_mode(False)
    actor = DeterministicActor(model.policy).eval()
    target = args.output_dir.resolve() if args.output_dir else run/"deployment"
    target.mkdir(parents=True, exist_ok=not bool(args.output_dir))
    torch.onnx.export(actor, torch.zeros((1,n), dtype=torch.float32), str(target/"policy.onnx"),
                      input_names=["observation"], output_names=["action"], opset_version=17, dynamo=False)
    graph = onnx.load(target/"policy.onnx")
    metadata = {"observation_schema":spec["observation_schema"],
        "action_schema":spec["action_schema"], "purpose":"trained_wheelleg_ppo_simulation_only"}
    config = json.loads((run/'config.json').read_text())
    if config.get('training_mode') == 'joint_six_motor_torque':
        metadata.update(training_mode=config['training_mode'],
                        wheel_policy_multiplier=str(config['wheel_action_multiplier']))
    from robot_interface.policy_runtime import hip_control_digest
    metadata['hip_control_sha256'] = hip_control_digest(spec)
    metadata['gyro_transform_sha256'] = gyro_transform_digest(spec)
    onnx.helper.set_model_props(graph, metadata)
    onnx.checker.check_model(graph)
    onnx.save(graph, target/"policy.onnx")
    shutil.copy2(run/"policy_spec.json", target/"policy_spec.json")
    # A minimal inference bundle; no MuJoCo or PyTorch required for actual inference.
    (target/"robot_interface").mkdir(exist_ok=True)
    for name in ("__init__.py", "observation.py", "policy_runtime.py", "leg_geometry.py", "leg_motion.py"):
        shutil.copy2(PROJECT/"robot_interface"/name, target/"robot_interface"/name)
    sample = json.loads((PROJECT/"robot_interface"/"sample_state.json").read_text(encoding="utf-8"))
    sample['previous_hip_torque_nm'] = [0.0]*4
    sample['previous_hip_target_offset_rad'] = [0.0]*4
    sample['command_velocity_m_s'] = 0.0
    sample['command_yaw_rate_rad_s'] = 0.0
    (target/'sample_state.json').write_text(json.dumps(sample, indent=2))
    runtime = PolicyRuntime(target/"policy.onnx", spec, simulation_only=True)
    env = WheelLegBalanceEnv(model_path=run/"model"/"robot.xml", spec_path=run/"policy_spec.json", **sim)
    max_error = 0.0
    checked = 0
    for seed in range(10):
        options={'command_velocity_m_s':(0.,.1,-.1)[seed%3],
            'command_yaw_rate_rad_s':(0.,.35,-.35)[(seed//3)%3]}
        if spec.get('leg_motion'):
            options['leg_motion']={'mode':'heave' if seed%2 else 'sway',
                'amplitude_m':spec['leg_motion']['max_amplitude_m'],
                'period_s':max(6.,spec['leg_motion']['period_range_s'][0])}
        obs, _ = env.reset(seed=30000+seed,options=options)
        for _ in range(800 if spec.get('leg_motion') else 100):
            pytorch_action, _ = model.predict(obs, deterministic=True)
            onnx_action, _ = runtime.infer(obs[None, :])
            max_error = max(max_error, float(np.max(np.abs(pytorch_action - onnx_action[0]))))
            np.testing.assert_allclose(onnx_action[0], pytorch_action, atol=1e-5, rtol=1e-5)
            checked += 1
            obs, _, term, trunc, _ = env.step(pytorch_action)
            if term or trunc:
                break
    env.close()
    onnx_eval = evaluate(OnnxAgent(runtime), run/"model"/"robot.xml", run/"policy_spec.json",
                         episodes=args.validation_episodes, seed=10000,
                         drift_limit_m=config.get('qualification_drift_limit_m', .3), **sim)
    from .train_length import validation_scenarios
    from robot_interface.leg_motion import is_dance, is_visible
    motion_checks = {'stand':onnx_eval}
    scenarios = validation_scenarios(env.max_steps*env.dt,response=config.get('response_training',False),
                                            extended=config.get('turn_residual',False),
                                            turn_recovery='turn_recovery' in spec,
                                            arc_precision=config.get('arc_precision',False),
                                            temporal_drive=config.get('temporal_drive',False),
                                            max_speed=spec.get('velocity_command',{}).get('max_m_s',.15),
                                            max_yaw_rate=spec.get('yaw_command',{}).get('max_rad_s',.5),
                                            motion=bool(spec.get('leg_motion')),dance=is_dance(spec),visible=is_visible(spec))
    for name,options in scenarios.items():
        if options is not None:
            motion_checks[name] = evaluate(OnnxAgent(runtime),run/'model/robot.xml',run/'policy_spec.json',
                episodes=args.validation_episodes,seed=10000,drift_limit_m=config.get('qualification_drift_limit_m',.1),
                reset_options=options,progress=True,progress_label='onnx_'+name,**sim)
    failed = [name for name,row in motion_checks.items() if row['horizon_success_rate'] < 1.]
    if config.get('arc_precision'):
        from .acceptance import assess
        checks = assess(motion_checks,'',scenarios)['scenarios']
        # This short export check supplements the independent 16-episode holdout.
        failures = {name:[key for key in row['failed_metrics'] if key != 'episodes']
                    for name,row in checks.items()}
        failed = [name for name,metrics in failures.items() if metrics]
    report = {"checkpoint":args.checkpoint, "simulation":sim, "numeric_samples":checked, "max_absolute_action_error":max_error,
              "onnx_validation_passed":not failed, "closed_loop_evaluation":onnx_eval,
              "drive_scenarios":motion_checks,
              "hardware_tested":False}
    report_path = (target if args.output_dir else run)/"onnx-validation.json"
    if config.get('arc_precision'):
        report['failed_metrics'] = {name:failures[name] for name in failed}
    report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    if config.get('turn_residual') and failed:
        raise ValueError('ONNX closed-loop validation failed: '+', '.join(failed))
    (target/"infer_sample.py").write_text('''"""Offline state-to-torque prediction only; no motor commands are sent."""
import json
from pathlib import Path
from robot_interface.observation import HeadingTracker, ObservationHistory, load_spec, build_observation, action_to_command, LENGTH_SCHEMA
from robot_interface.policy_runtime import PolicyRuntime

root = Path(__file__).resolve().parent
spec = load_spec(root / "policy_spec.json")
state = json.loads((root / "sample_state.json").read_text(encoding="utf-8"))
policy = PolicyRuntime(root / "policy.onnx", spec, simulation_only=True)
action, torque = policy.infer(build_observation(HeadingTracker(spec)(state), spec, ObservationHistory(spec)))
result = {"normalized_action":action.tolist(), "wheel_torque_request_nm":torque.tolist(),
          "motor_commands_sent":False}
result['hip_target_rad' if spec['observation_schema']==LENGTH_SCHEMA else 'hip_torque_request_nm'] = action_to_command(action,spec)[1].tolist()
print(json.dumps(result, ensure_ascii=False, indent=2))
''', encoding="utf-8")
    assessment_path=run/'acceptance.json'
    assessment=json.loads(assessment_path.read_text()) if assessment_path.is_file() else {}
    checkpoint_hash=hashlib.sha256((run/args.checkpoint).read_bytes()).hexdigest()
    if assessment.get('checkpoint_sha256') != checkpoint_hash:
        assessment={'schema':'wheelleg_sim_acceptance_v1','grade':'unassessed',
                    'checkpoint_sha256':checkpoint_hash,'hardware_tested':False}
    assessment.update(onnx_sha256=hashlib.sha256((target/'policy.onnx').read_bytes()).hexdigest(),
                      spec_sha256=hashlib.sha256((target/'policy_spec.json').read_bytes()).hexdigest())
    (target/'acceptance.json').write_text(json.dumps(assessment,indent=2)+'\n')
    document_bundle(run, args.checkpoint, target)
    if spec['observation_schema']==LENGTH_SCHEMA:
        config = {'schema':'wheelleg_ground_v1', 'release':project_release(),
                  'control_mode':'ground_trial', 'serial':'/dev/ttyUSB0', 'baud':460800, 'profile':9,
                  'policy':{'directory':'.',
                            'onnx_sha256':hashlib.sha256((target/'policy.onnx').read_bytes()).hexdigest(),
                            'spec_sha256':hashlib.sha256((target/'policy_spec.json').read_bytes()).hexdigest()},
                  'logging':{'directory':'logs-length','max_bytes':20971520,'backups':4}}
        (target/'ground_config.json').write_text(json.dumps(config,indent=2)+'\n')
    print(json.dumps({"deployment_bundle":str(target), "numeric_samples":checked,
                      "max_absolute_action_error":max_error,
                      **{k:v for k,v in onnx_eval.items() if k != "trials"}}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
