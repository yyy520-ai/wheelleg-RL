"""Re-express working models and a frozen PPO policy in hardware motor coordinates.

This is an algebraic coordinate migration, not training. Historical runs stay
unchanged. Run once from the project; output directories must not exist.
"""
import copy
import hashlib
import json
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET
import zipfile

import mujoco
import numpy as np
import onnx
from onnx import helper, numpy_helper
import torch
from stable_baselines3 import PPO

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from motor_convention import apply_motor_directions, DRIVEN_JOINTS
from robot_interface.observation import load_spec, state_from_mujoco
from robot_interface.policy_runtime import PolicyRuntime
from wheelleg_rl.env import WheelLegBalanceEnv

SOURCE = ROOT / 'outputs/wheelleg-ppo/20261101-calibrated-pd-wheels'
TARGET = ROOT / 'outputs/wheelleg-ppo/20261101-motor-directions-v2'
AUDIT = ROOT / 'outputs/motor-directions-20261101'
OBS_SIGN = np.array([1]*6 + [-1]*8 + [1]*4, dtype=np.float32)


def dump(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2), encoding='utf-8')


def main():
    if TARGET.exists() or AUDIT.exists():
        raise FileExistsError('Migration output exists; inspect it before rerunning')
    AUDIT.mkdir(parents=True)
    TARGET.mkdir(parents=True)
    # Keep a recovery copy of every generated artifact being replaced.
    model_dir = ROOT / '模型/local_mveopfa7_g1s23n_mjcf_stl'
    for relative in ('robot_interface/policy_spec.json', 'robot_interface/sample_state.json',
                     'outputs/vertical-calibration/reference.json'):
        destination = AUDIT / 'before' / relative
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(ROOT / relative, destination)
    for name in ('robot.ground-scene.xml', 'robot.motion-test.xml'):
        shutil.copy2(model_dir / name, AUDIT / ('before-' + name))

    from build_ground_scene import prepare as build_ground
    from prepare_motion_model import prepare as build_motion
    from calibrate_vertical_pose import calculate
    build_ground(); build_motion()
    _, _, reference = calculate()
    assert reference['kinematic_checks_passed']
    old_spec = load_spec(SOURCE / 'policy_spec.json')
    np.testing.assert_allclose(reference['q_ref_rad'], -np.array(old_spec['encoder_calibration']['q_ref_rad']), atol=1e-10)
    dump(ROOT / 'outputs/vertical-calibration/reference.json', reference)
    spec = copy.deepcopy(old_spec)
    spec.update(observation_schema='wheelleg_balance_motor_directions_v2',
                action_schema='wheel_joint_normalized_torque_v1',
                stage='hardware_motor_direction_migration_of_trained_policy',
                joint_sign_convention='Viewed from output shaft toward motor: DM3519 positive torque CW (local -Z); M3508 positive current/torque CCW (local +Z). Mirrored body frames retained; gear 1')
    spec['encoder_calibration'].update(
        schema='vertical_fixture_dm_cw_m3508_ccw_v2', q_ref_rad=reference['q_ref_rad'],
        reference_model_sha256=reference['source_sha256'], motor_signs=[1]*4,
        formula='q_model = q_ref + output_position_rad (v2 feedback already divided by reduction)',
        raw_motor_formula='q_model = q_ref + (unwrapped_motor_rad - reference_motor_rad) / reduction',
        state_packet_angles='v2 wire: relative output-CW rad; policy state: q_ref plus wire angle',
        direction_confirmed_by_user=True, hardware_calibrated=False)
    dump(ROOT / 'robot_interface/policy_spec.json', spec)
    dump(TARGET / 'policy_spec.json', spec)
    dump(TARGET / 'vertical-reference.json', reference)

    shutil.copytree(SOURCE / 'model', TARGET / 'model')
    xml_path = TARGET / 'model/robot.xml'
    xml = ET.fromstring(xml_path.read_text(encoding='utf-8'))
    apply_motor_directions(xml)
    xml_path.write_text(ET.tostring(xml, encoding='unicode', xml_declaration=True), encoding='utf-8')

    torch.set_num_threads(1)
    old = PPO.load(SOURCE / 'best_model.zip', device='cpu')
    new = PPO.load(SOURCE / 'best_model.zip', device='cpu')
    # Actor and critic receive new_obs; old_obs = OBS_SIGN * new_obs.
    with torch.no_grad():
        for net in (new.policy.mlp_extractor.policy_net, new.policy.mlp_extractor.value_net):
            layer = next(x for x in net if isinstance(x, torch.nn.Linear))
            assert layer.in_features == 18
            layer.weight.mul_(torch.from_numpy(OBS_SIGN)[None, :])
        assert new.policy.action_net.out_features == 2  # Wheel action directions unchanged.
    # Adam moments are tied to old parameters; future training starts fresh moments.
    new.policy.optimizer.state.clear()
    new.save(TARGET / 'best_model.zip')

    dep = TARGET / 'deployment'
    dep.mkdir()
    graph = onnx.load(SOURCE / 'deployment/policy.onnx')
    input_name, output_name = graph.graph.input[0].name, graph.graph.output[0].name
    for node in graph.graph.node:
        for i, name in enumerate(node.input):
            if name == input_name: node.input[i] = 'legacy_observation'
            elif name == output_name: node.input[i] = 'legacy_action'
        for i, name in enumerate(node.output):
            if name == output_name: node.output[i] = 'legacy_action'
    graph.graph.initializer.extend([
        numpy_helper.from_array(OBS_SIGN[None, :], 'cw_observation_sign'),
        numpy_helper.from_array(np.array([[1, 1]], np.float32), 'cw_action_sign')])
    graph.graph.node.insert(0, helper.make_node('Mul', [input_name, 'cw_observation_sign'], ['legacy_observation']))
    graph.graph.node.append(helper.make_node('Mul', ['legacy_action', 'cw_action_sign'], [output_name]))
    helper.set_model_props(graph, {'observation_schema': spec['observation_schema'],
        'action_schema': spec['action_schema'], 'purpose': 'trained_policy_hardware_motor_direction_migration'})
    onnx.checker.check_model(graph)
    onnx.save(graph, dep / 'policy.onnx')
    dump(dep / 'policy_spec.json', spec)
    dump(dep / 'vertical-reference.json', reference)
    shutil.copytree(ROOT / 'robot_interface', dep / 'robot_interface',
                    ignore=shutil.ignore_patterns('__pycache__', '*.onnx', '*before*', 'test_*', '*.md', '*.json'))
    shutil.copy2(SOURCE / 'deployment/infer_sample.py', dep / 'infer_sample.py')
    state = json.loads((ROOT / 'robot_interface/sample_state.json').read_text(encoding='utf-8'))
    state['joint_coordinate_convention'] = 'dm_cw_m3508_ccw_v2'
    for field in ('hip_position_rad', 'hip_velocity_rad_s'):
        state[field] = [-v for v in state[field]]
    dump(ROOT / 'robot_interface/sample_state.json', state)
    dump(dep / 'sample_state.json', state)

    # Small, targeted checks of the sign migration, not another acceptance campaign.
    runtime = PolicyRuntime(dep / 'policy.onnx', spec)
    old_runtime = PolicyRuntime(SOURCE / 'deployment/policy.onnx', old_spec)
    rng = np.random.default_rng(20261101)
    max_action_error = 0.
    for obs in rng.uniform(-1, 1, (32, 18)).astype(np.float32):
        old_action, _ = old.predict(obs, deterministic=True)
        new_action, _ = new.predict(obs * OBS_SIGN, deterministic=True)
        onnx_action, _ = runtime.infer((obs * OBS_SIGN)[None, :])
        old_onnx, _ = old_runtime.infer(obs[None, :])
        np.testing.assert_allclose(new_action, old_action, atol=1e-6)
        np.testing.assert_allclose(onnx_action, old_onnx, atol=1e-6)
        np.testing.assert_allclose(onnx_action[0], new_action, atol=1e-6)
        max_action_error = max(max_action_error, float(np.max(np.abs(onnx_action[0] - old_action))))
    old_env = WheelLegBalanceEnv(SOURCE / 'model/robot.xml', SOURCE / 'policy_spec.json')
    new_env = WheelLegBalanceEnv(TARGET / 'model/robot.xml', TARGET / 'policy_spec.json')
    old_obs, _ = old_env.reset(seed=611010)
    new_obs, _ = new_env.reset(seed=611010)
    driven = [new_env.model.joint(n).id for n in DRIVEN_JOINTS]
    expected_y = [1, 1, -1, -1, -1, 1]
    for j, y in zip(driven, expected_y):
        assert new_env.data.xaxis[j, 1] * y > .99
    np.testing.assert_array_equal(new_env.model.actuator_gear[:, 0], np.ones(6))
    maximum_pose_error = 0.
    for step in range(300):
        np.testing.assert_allclose(new_obs, old_obs * OBS_SIGN, atol=2e-5)
        action, _ = old_runtime.infer(old_obs[None, :])
        new_action, _ = runtime.infer(new_obs[None, :])
        old_obs, _, ot, ox, _ = old_env.step(action[0])
        new_obs, _, nt, nx, _ = new_env.step(new_action[0])
        error = float(np.max(np.abs(old_env.data.xpos - new_env.data.xpos)))
        maximum_pose_error = max(maximum_pose_error, error)
        assert error < 1e-6 and (ot, ox) == (nt, nx)
        assert not (nt or nx), 'Unexpected early termination of 3-second migration check'
    # The working scene must also agree with the frozen migrated model.
    working = WheelLegBalanceEnv()
    wo, _ = working.reset(seed=611010)
    baseline, _ = new_env.reset(seed=611010)
    np.testing.assert_allclose(wo, baseline, atol=1e-7)
    np.testing.assert_allclose(working.data.xpos, new_env.data.xpos, atol=1e-7)
    for env in (old_env, new_env, working): env.close()
    try:
        PolicyRuntime(SOURCE / 'deployment/policy.onnx', spec)
    except ValueError:
        pass
    else:
        raise AssertionError('Legacy policy accepted a new coordinate spec')
    report = {'passed': True, 'source_run': str(SOURCE), 'new_run': str(TARGET),
              'coordinate_change': 'q_new=-q_old, dq_new=-dq_old, tau_new=-tau_old for four DM3519 joints; M3508 wheels and passive coordinates unchanged',
              'q_ref_rad': reference['q_ref_rad'], 'random_observation_checks': 32,
              'max_action_error': max_action_error, 'paired_simulation_seconds': 3,
              'max_body_position_error_m': maximum_pose_error,
              'vertical_closure_gap_m': reference['closure_gap_m'],
              'retrained': False, 'optimizer_moments_reset': True, 'hardware_tested': False}
    dump(AUDIT / 'verification.json', report)
    dump(TARGET / 'coordinate-migration.json', report)
    config = json.loads((SOURCE / 'config.json').read_text(encoding='utf-8'))
    config.update(source_run=str(SOURCE), requested_steps=0, coordinate_migration=True,
                  model_sha256=hashlib.sha256(xml_path.read_bytes()).hexdigest())
    dump(TARGET / 'config.json', config)
    dump(dep / 'manifest.json', {'source_run': str(TARGET), 'observation_schema': spec['observation_schema'],
                               'action_schema': spec['action_schema'], 'hardware_tested': False})
    (ROOT / 'outputs/wheelleg-ppo/recommended-run.txt').write_text(str(TARGET)+'\n', encoding='utf-8')
    (dep / 'README.md').write_text(
        '# 按实物电机方向定义的策略包\n\n从输出轴看向电机：四个3519顺时针为正；两个3508逆时针为正。'
        '原策略经过等价坐标转换，无重新训练。四关节PD目标仍为0，Kp=50、Kd=0.8；'
        '两轮由PPO输出±2.8 N·m。q_ref和接口版本见policy_spec.json。'
        '不可混用旧策略与新坐标。当前仅完成仿真等价检查，未执行实物闭环。\n'
        '运行python infer_sample.py可检查离线推理，不发送电机指令。\n', encoding='utf-8')
    files = {str(p.relative_to(dep)).replace('\\', '/'): hashlib.sha256(p.read_bytes()).hexdigest()
             for p in dep.rglob('*') if p.is_file() and '__pycache__' not in p.parts}
    dump(dep / 'transfer-manifest.json', files)
    with zipfile.ZipFile(AUDIT / 'policy-20261101-motor-directions.zip', 'w', zipfile.ZIP_DEFLATED) as archive:
        for p in dep.rglob('*'):
            if p.is_file() and '__pycache__' not in p.parts: archive.write(p, p.relative_to(dep))
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == '__main__': main()
