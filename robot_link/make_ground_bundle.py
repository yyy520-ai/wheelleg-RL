"""Build a pinned upper-only ground release; never reads or modifies MCU firmware."""
import argparse
import hashlib
import json
from pathlib import Path
import zipfile


def main():
    root = Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=root / 'outputs/upper-ground-20261102-gyrofix.zip')
    parser.add_argument('--policy-dir', type=Path,
                        default=root / 'outputs/wheelleg-ppo/20261102-body-gyro-v3/deployment')
    parser.add_argument('--config', type=Path, default=root / 'robot_link/ground_config.example.json')
    parser.add_argument('--release-notes', type=Path, default=root / 'robot_link/GROUND_RELEASE_20261102.md')
    args = parser.parse_args()
    config = json.loads(args.config.read_text(encoding='utf-8'))
    control_mode = config.get('control_mode', 'ground')
    if control_mode not in ('ground', 'airborne', 'ground_trial'):
        raise ValueError('Unknown control_mode')
    from .airborne import AIRBORNE_LIMITS
    from .ground_trial import GROUND_TRIAL_LIMITS
    files = {}
    for name in ('policy.onnx', 'policy_spec.json'):
        data = (args.policy_dir / name).read_bytes()
        key = 'onnx_sha256' if name.endswith('.onnx') else 'spec_sha256'
        if hashlib.sha256(data).hexdigest() != config['policy'][key]:
            raise ValueError('Pinned policy mismatch: ' + name)
        files['policy/' + name] = data
    for name in ('__init__.py', 'protocol.py', 'protocol_v2.py', 'transport.py',
                 'upper_v2.py', 'full_v2.py', 'wheel_probe.py', 'ground_runtime.py',
                 'ground_control.py', 'airborne.py', 'check_airborne.py',
                 'ground_trial.py', 'check_ground_trial.py',
                 'check_ground.py', 'check_full_v2.py', 'check_run_v2.py',
                 'v2-full-state-vectors.json', 'v2-firmware-vectors.json'):
        files['robot_link/' + name] = (root / 'robot_link' / name).read_bytes()
    for name in ('__init__.py', 'observation.py', 'policy_runtime.py'):
        files['robot_interface/' + name] = (root / 'robot_interface' / name).read_bytes()
    for name in ('run_ground.sh', 'check_ground.sh'):
        files[name] = (root / 'robot_link' / name).read_text(encoding='utf-8').replace('\r\n', '\n').encode()
    files['ground_config.json'] = (json.dumps(config, indent=2) + '\n').encode()
    files['RELEASE.md'] = args.release_notes.read_bytes()
    manifest = {'release': config['release'], 'protocol_version': 2, 'profile': 5,
                'baud': 460800, 'ttl_ms': 30, 'policy_rate_hz': 100,
                'policy_torque_scale_nm': 2.8,
                'wheel_torque_limit_nm': (AIRBORNE_LIMITS['wheel_torque_cap_nm'] if control_mode == 'airborne' else
                                          GROUND_TRIAL_LIMITS['wheel_torque_cap_nm'] if control_mode == 'ground_trial' else 2.8),
                'control_mode': control_mode,
                'airborne_limits': AIRBORNE_LIMITS if control_mode == 'airborne' else None,
                'ground_trial_limits': GROUND_TRIAL_LIMITS if control_mode == 'ground_trial' else None,
                'auto_start': False,
                'MCU_changes_required': False,
                'files': {name: hashlib.sha256(data).hexdigest() for name, data in files.items()}}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(args.output, 'w', zipfile.ZIP_DEFLATED) as archive:
        for name, data in files.items():
            archive.writestr(name, data)
        archive.writestr('manifest.json', json.dumps(manifest, indent=2) + '\n')
    print(json.dumps({'output': str(args.output), 'files': len(files),
                      'sha256': hashlib.sha256(args.output.read_bytes()).hexdigest()}))


if __name__ == '__main__':
    main()
