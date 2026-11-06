"""Prepare calibrated input contract, train, independently evaluate and export PPO."""
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

ROOT = Path('E:/RL')
RUN = ROOT / 'outputs/wheelleg-ppo/20261101-calibrated-pd-wheels'
PY = ROOT / '.venv/Scripts/python.exe'


def save(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2), encoding='utf-8')


def execute(*args):
    print('RUN', *map(str, args), flush=True)
    subprocess.run([str(PY), *map(str, args)], cwd=ROOT, check=True)


def main():
    os.environ['PYTHONIOENCODING'] = 'utf-8'
    if RUN.exists():
        raise RuntimeError('Run directory already exists; refuse to overwrite')
    sys.path.insert(0, str(ROOT))
    import numpy as np
    import torch
    from robot_interface.observation import build_observation
    from wheelleg_rl.env import DEFAULT_MODEL, DEFAULT_SPEC
    reference_path = ROOT/'outputs/vertical-calibration/reference.json'
    reference = json.loads(reference_path.read_text(encoding='utf-8'))
    assert reference['kinematic_checks_passed']
    assert hashlib.sha256(DEFAULT_MODEL.read_bytes()).hexdigest() == reference['source_sha256']
    tree = ET.fromstring(DEFAULT_MODEL.read_text(encoding='utf-8'))
    for n in reference['passive_joint_order']:
        assert tree.find(f".//joint[@name='{n}']").get('limited') == 'false'
    destination = ROOT/'robot_interface/encoder_calibration.py'
    if destination.exists():
        raise RuntimeError('Calibration module already exists; inspect before replacing')
    shutil.copy2(Path(__file__).with_name('encoder_calibration.py'), destination)
    from robot_interface.encoder_calibration import motor_to_model_position
    spec = json.loads(DEFAULT_SPEC.read_text(encoding='utf-8'))
    assert spec['hip_zero_rad'] == [0,0,0,0]
    backup = ROOT/'robot_interface/policy_spec.before-20261101.json'
    if not backup.exists():
        shutil.copy2(DEFAULT_SPEC, backup)
    spec['stage'] = 'calibrated_input_contract_for_pd_hips_and_ppo_wheels'
    spec['encoder_calibration'] = {
        'schema': 'vertical_fixture_motor_shaft_v1',
        'q_ref_rad': reference['q_ref_rad'],
        'reference_model_sha256': reference['source_sha256'],
        'reference_pose': 'thighs vertical in linkage plane, base level',
        'formula': 'q_model = q_ref + sign * (unwrapped_motor_rad - reference_motor_rad) / reduction',
        'nominal_reduction_from_screenshot': 19.20321,
        'motor_signs': [None]*4, 'reference_motor_rad': [None]*4,
        'hardware_calibrated': False,
        'state_packet_angles': 'canonical model output-axis radians after calibration',
        'standing_pd_target_rad': [0,0,0,0],
        'requires_recalibration_after_motor_restart': True,
        'velocity_units_require_independent_confirmation': True,
    }
    save(DEFAULT_SPEC, spec)
    # Independent input consistency check: arbitrary startup offsets and all sign
    # combinations must recover the same canonical observation, without double subtraction.
    rng = np.random.default_rng(20261101)
    qref = np.array(reference['q_ref_rad'])
    ratio = np.full(4, 19.20321)
    state = json.loads((ROOT/'robot_interface/sample_state.json').read_text(encoding='utf-8'))
    max_error = 0.0
    for i in range(1024):
        signs = np.array([1 if i & (1 << k) else -1 for k in range(4)])
        offset = rng.uniform(-10,10,4)
        q = rng.uniform(-1.5,1.5,4)
        motor = offset + signs*ratio*(q-qref)
        recovered = motor_to_model_position(motor, offset, signs, ratio, qref)
        max_error = max(max_error,float(np.max(np.abs(recovered-q))))
        np.testing.assert_allclose(recovered, q, atol=1e-12, rtol=0)
        state['hip_position_rad'] = q.tolist()
        expected = build_observation(state, spec)
        state['hip_position_rad'] = recovered.tolist()
        np.testing.assert_allclose(build_observation(state, spec), expected, atol=1e-7, rtol=0)
    # Unknown/invalid physical calibration must not silently become a usable zero.
    for signs in ([None]*4, [0]*4):
        try:
            motor_to_model_position([0]*4,[0]*4,signs,ratio,qref)
        except ValueError:
            pass
        else:
            raise AssertionError('Unknown calibration accepted')
    print('CALIBRATION_CHECK_PASSED', max_error, flush=True)
    execute('-m', 'wheelleg_rl.check_env')
    execute('-m','wheelleg_rl.train','--steps',524288,'--envs',8,'--seed',11,
            '--learning-rate',0.00005,'--resume',ROOT/'outputs/wheelleg-ppo/20261019-225648/best_model.zip',
            '--run-dir', RUN)
    shutil.copy2(reference_path, RUN/'vertical-reference.json')
    save(RUN/'calibration-validation.json', {'samples':1024,'max_angle_error_rad':max_error,
         'all_16_sign_combinations_tested':True,'observation_consistency_passed':True,
         'invalid_calibration_rejected':True,'hardware_tested':False,
         'simulated_signs_and_offsets_are_test_fixtures_not_hardware_settings':True})
    execute('-m','wheelleg_rl.evaluate',RUN,'--episodes',30,'--seed',611010,'--output','acceptance-evaluation.json')
    execute('-m','wheelleg_rl.export_policy',RUN)
    shutil.copy2(destination,RUN/'deployment/robot_interface/encoder_calibration.py')
    shutil.copy2(reference_path,RUN/'deployment/vertical-reference.json')
    execute('-m','wheelleg_rl.make_report',RUN)
    execute(RUN/'deployment/infer_sample.py')
    acceptance=json.loads((RUN/'acceptance-evaluation.json').read_text(encoding='utf-8'))
    onnx=json.loads((RUN/'onnx-validation.json').read_text(encoding='utf-8'))
    summary={k:v for k,v in acceptance.items() if k!='trials'}
    summary.update(max_drift_m=max(r['max_drift_m'] for r in acceptance['trials']),
        max_yaw_deg=max(r['max_yaw_deviation_deg'] for r in acceptance['trials']),
        max_hip_torque_nm=max(r['peak_hip_torque_nm'] for r in acceptance['trials']),
        onnx_max_action_error=onnx['max_absolute_action_error'],
        calibrated_input_validation_passed=True,hardware_tested=False)
    save(RUN/'acceptance-summary.json',summary)
    passed=acceptance['qualified_balance_rate']==1 and onnx['closed_loop_evaluation']['qualified_balance_rate']==1
    if passed:
        (ROOT/'outputs/wheelleg-ppo/recommended-run.txt').write_text(str(RUN),encoding='utf-8')
    summary['recommended_pointer_updated']=passed
    save(RUN/'completion.json',summary)
    print('COMPLETED',json.dumps(summary,ensure_ascii=False),flush=True)


if __name__=='__main__':
    main()
