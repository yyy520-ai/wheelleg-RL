"""Package a pinned profile-9 upper controller; never flash MCU firmware."""
import argparse
import hashlib
import json
from pathlib import Path
import zipfile


def main():
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True, help='New ZIP path')
    parser.add_argument('--policy-dir', type=Path, required=True)
    parser.add_argument('--config', type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error('Output already exists; choose a new ZIP path')
    config = json.loads(args.config.read_text(encoding='utf-8'))
    if config.get('profile') != 9 or config.get('baud') != 460800:
        raise ValueError('Expected profile 9 at 460800 baud')
    if config.get('control_mode') != 'ground_trial':
        raise ValueError('Package requires ground_trial limits')
    from .ground_control import load_runtime
    from .ground_trial import trial_limits
    runtime = load_runtime(args.policy_dir, profile=config['profile'])
    files = {}
    for name, key in (('policy.onnx', 'onnx_sha256'), ('policy_spec.json', 'spec_sha256')):
        data = (args.policy_dir / name).read_bytes()
        if hashlib.sha256(data).hexdigest() != config['policy'][key]:
            raise ValueError('Pinned policy mismatch: ' + name)
        files['policy/' + name] = data
    for name in ('__init__.py', 'protocol.py', 'protocol_v2.py', 'transport.py',
                 'upper_v2.py', 'full_v2.py', 'wheel_probe.py', 'friction_probe.py',
                 'ground_runtime.py', 'ground_control.py', 'airborne.py',
                 'ground_trial.py', 'check_link.py', 'trial_report.py', 'trial_timeline.py',
                 'trial_timeline.html'):
        files['robot_link/' + name] = (root / 'robot_link' / name).read_bytes()
    for name in ('__init__.py', 'observation.py', 'policy_runtime.py', 'leg_geometry.py', 'leg_motion.py'):
        files['robot_interface/' + name] = (root / 'robot_interface' / name).read_bytes()
    for name in ('run_ground.sh', 'check_ground.sh'):
        files[name] = (root / 'robot_link' / name).read_bytes()
    config['policy']['directory'] = 'policy'
    files['ground_config.json'] = (json.dumps(config, indent=2) + '\n').encode()
    assessment_path=args.policy_dir/'acceptance.json'
    grade='unassessed'
    if assessment_path.is_file():
        assessment=json.loads(assessment_path.read_text())
        if any(assessment.get(key) != config['policy'][key] for key in ('onnx_sha256','spec_sha256')):
            raise ValueError('Simulation assessment belongs to a different policy/spec')
        grade=assessment['grade']
        files['acceptance.json']=assessment_path.read_bytes()
    manifest = {'release': config['release'], 'protocol_version': 2, 'profile': config['profile'],
                'baud': 460800, 'ttl_ms': 30, 'policy_rate_hz': 100,
                'policy_torque_scale_nm': 2.8, 'wheel_torque_limit_nm': .8,
                'hip_torque_scale_nm': runtime.spec.get('hip_torque_scale_nm'), 'hip_torque_limit_nm': 3.5,
                'control_mode': 'ground_trial', 'ground_trial_limits': trial_limits(config['profile']),
                'auto_start': False, 'run_pd_enabled': config['profile']==9,
                'simulation_grade':grade,'hardware_tested':False,
                'hip_pd': runtime.spec.get('hip_pd'),
                'history_frames': runtime.spec.get('history_frames'),
                'velocity_command': runtime.spec.get('velocity_command'),
                'yaw_command': runtime.spec.get('yaw_command'),
                'controller_features':{'bounded_run_seconds':True,
                                       'per_command_control_samples':True,'offline_trial_report':True},
                'files': {name: hashlib.sha256(data).hexdigest() for name, data in files.items()}}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(args.output, 'x', zipfile.ZIP_DEFLATED) as archive:
        for name, data in files.items():
            archive.writestr(name, data)
        archive.writestr('manifest.json', json.dumps(manifest, indent=2) + '\n')
    print(json.dumps({'output': str(args.output), 'files': len(files),
                      'sha256': hashlib.sha256(args.output.read_bytes()).hexdigest()}))


if __name__ == '__main__':
    main()
