"""Derive fixture references from the current working scene; no motor I/O."""
import hashlib
import json
from pathlib import Path
import time

import mujoco
import numpy as np

from calibrate_mass import load_model

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / '模型/local_mveopfa7_g1s23n_mjcf_stl/robot.ground-scene.xml'
OUT = ROOT / 'outputs/vertical-calibration'
HIPS = ['1腿大腿_joint', '2腿大腿_joint', '3大腿_joint', '4大腿_joint']
KNEES = ['1腿小腿_joint', '2腿小腿_joint', '3小腿_joint', '4小腿_joint']


def calculate():
    model = load_model(SOURCE.read_text(encoding='utf-8'), SOURCE.parent)
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    data.qpos[2] += .15  # Suspended fixture preview, clear of the ground.
    mujoco.mj_forward(model, data)
    hips = [model.joint(n).id for n in HIPS]
    knees = [model.joint(n).id for n in KNEES]
    hi = model.jnt_qposadr[hips]
    ki = model.jnt_qposadr[knees]
    base = model.body('base_link').id
    down = data.xmat[base].reshape(3, 3) @ np.array([0., 0., -1.])
    refs = []
    lengths = []
    for h, k in zip(hips, knees):
        axis = data.xaxis[h]
        v = data.xanchor[k] - data.xanchor[h]
        # The hinge centers have lateral offsets. Vertical refers to their
        # projection onto the linkage plane, not a diagonal across shaft widths.
        v = v - axis * np.dot(axis, v)
        target = down - axis * np.dot(axis, down)
        refs.append(np.arctan2(np.dot(axis, np.cross(v, target)), np.dot(v, target)))
        lengths.append(np.linalg.norm(v))
    refs = np.array(refs)
    pairs = [(model.site(f'closure_{i:03d}_a_site').id,
              model.site(f'closure_{i:03d}_b_site').id) for i in (1, 2)]

    def residual():
        mujoco.mj_forward(model, data)
        return np.concatenate([data.site_xpos[a] - data.site_xpos[b] for a, b in pairs])

    # Follow the existing assembly branch in small steps, solving passive angles.
    path = []
    for alpha in np.linspace(0, 1, 101):
        data.qpos[hi] = alpha * refs
        for _ in range(40):
            r = residual()
            jac = np.zeros((6, 4))
            for j, index in enumerate(ki):
                old = data.qpos[index]
                data.qpos[index] = old + 1e-6
                jac[:, j] = (residual() - r) / 1e-6
                data.qpos[index] = old
            delta = np.linalg.lstsq(jac, -r, rcond=None)[0]
            data.qpos[ki] += delta
            if np.linalg.norm(delta) < 1e-11:
                break
        r = residual()
        angles = data.qpos[model.jnt_qposadr[hips + knees]]
        limits = model.jnt_range[hips + knees]
        path.append({'fraction': float(alpha), 'closure_gap_m': float(np.max(np.linalg.norm(r.reshape(2,3), axis=1))),
                     'within_joint_limits': bool(np.all(~model.jnt_limited[hips+knees].astype(bool) | ((angles >= limits[:,0]) & (angles <= limits[:,1])))),
                     'passive_rad': data.qpos[ki].tolist()})
    residual()
    errors = []
    for h, k in zip(hips, knees):
        axis = data.xaxis[h]
        v = data.xanchor[k] - data.xanchor[h]
        v -= axis * np.dot(axis, v)
        errors.append(float(np.rad2deg(np.arccos(np.clip(np.dot(v / np.linalg.norm(v), down), -1, 1)))))
    all_joints = hips + knees
    joint_limits = []
    for j in all_joints:
        angle = float(data.qpos[model.jnt_qposadr[j]])
        low, high = model.jnt_range[j]
        limited = bool(model.jnt_limited[j])
        joint_limits.append({'joint': model.joint(j).name, 'angle_deg': float(np.rad2deg(angle)),
                             'limited': limited, 'range_deg': np.rad2deg([low, high]).tolist() if limited else None,
                             'excess_deg': float(np.rad2deg(max(low-angle, angle-high, 0))) if limited else 0.0})
    report = {
        'source_model': str(SOURCE), 'source_sha256': hashlib.sha256(SOURCE.read_bytes()).hexdigest(),
        'joint_order': HIPS, 'q_ref_rad': refs.tolist(), 'q_ref_deg': np.rad2deg(refs).tolist(),
        'definition': 'Hip-to-knee axis separation projected into each linkage plane points along base -Z; base must be level for gravity-vertical fixture.',
        'preview_base_lift_m': .15,
        'projected_thigh_length_m': lengths, 'vertical_error_deg': errors,
        'passive_joint_order': KNEES, 'passive_q_ref_rad': data.qpos[ki].tolist(),
        'closure_gap_m': path[-1]['closure_gap_m'],
        'path_max_closure_gap_m': max(p['closure_gap_m'] for p in path),
        'path_all_joint_limits_ok': all(p['within_joint_limits'] for p in path),
        'joint_limit_checks': joint_limits,
        'validation_scope': 'Kinematic closure and model joint limits only; self-collision and physical fixture clearance not validated. Path is a branch check, not a motor trajectory.',
        'training_standing_reference_rad': [0, 0, 0, 0],
        'motor_sign': [1]*4, 'motor_reference_reading_rad': [None]*4,
        'joint_coordinate_convention': 'dm_cw_m3508_ccw_v2',
        'nominal_reduction_from_user_screenshot': 19.20321,
        'qpos': data.qpos.tolist(), 'path': path,
    }
    report['kinematic_checks_passed'] = bool(max(errors) < 1e-4 and report['path_max_closure_gap_m'] < 1e-6 and report['path_all_joint_limits_ok'])
    report['deployment_ready'] = False
    report['status'] = 'geometry_only_blocked_by_model_joint_limits' if not report['kinematic_checks_passed'] else 'geometry_valid_hardware_calibration_pending'
    return model, data, report


def main():
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('--view', action='store_true', help='Static kinematic preview; no physics stepping')
    parser.add_argument('--render', action='store_true', help='Save static diagnostic side-view image')
    args = parser.parse_args()
    model, data, report = calculate()
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / 'reference.json').write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
    print(json.dumps({k:v for k,v in report.items() if k not in ('path','qpos')}, ensure_ascii=False, indent=2))
    if not report['kinematic_checks_passed']:
        print('WARNING: requested vertical pose exceeds model joint limits. Diagnostic geometry only; NOT an approved calibration pose.')
    if args.render:
        from PIL import Image
        camera = mujoco.MjvCamera()
        camera.lookat[:] = data.xpos[model.body('base_link').id] + np.array([0, 0, -.04])
        camera.distance = .65
        camera.azimuth = 90
        camera.elevation = 0
        option = mujoco.MjvOption()
        option.geomgroup[2] = 0
        with mujoco.Renderer(model, height=720, width=960) as renderer:
            renderer.update_scene(data, camera=camera, scene_option=option)
            Image.fromarray(renderer.render()).save(OUT / 'vertical-pose-diagnostic.png')
    if args.view:
        from mujoco import viewer as viewer_api
        with viewer_api.launch_passive(model, data) as viewer:
            viewer.cam.lookat[:] = data.xpos[model.body('base_link').id]
            viewer.cam.distance = .7
            viewer.cam.azimuth = 90
            viewer.cam.elevation = -15
            viewer.opt.geomgroup[2] = 0
            while viewer.is_running():
                viewer.sync()
                time.sleep(.02)
    if not report['kinematic_checks_passed']:
        raise SystemExit(2)  # A computed result is not a passed feasibility check.


if __name__ == '__main__':
    main()
