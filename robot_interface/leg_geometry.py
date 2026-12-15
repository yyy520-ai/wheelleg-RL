"""Portable five-bar IK table; generated on the existing assembly branch from MJCF."""
import numpy as np


def validate_geometry(spec):
    g = spec['leg_geometry']
    lengths = np.asarray(g['length_m'], float)
    targets = np.asarray(g['joint_targets_rad'], float)
    if (lengths.ndim != 2 or lengths.shape[1] != 2 or len(lengths) < 3 or
            targets.shape != (len(lengths), 4) or not np.isfinite(lengths).all() or
            not np.isfinite(targets).all() or not (np.diff(lengths, axis=0) > 0).all() or
            (lengths <= 0).any() or (np.abs(targets) > .5).any()):
        raise ValueError('Invalid leg IK table or joint limits')
    nominal = np.asarray(g['nominal_length_m'], float)
    if nominal.shape != (2,) or not np.isfinite(nominal).all() or not np.all(
            (lengths[0] < nominal) & (nominal < lengths[-1])):
        raise ValueError('Nominal leg lengths must lie inside the IK table')
    if not np.allclose(joint_targets(nominal, spec, validate=False), 0, atol=1e-7):
        raise ValueError('Nominal length must map to calibrated zero joint stance')
    return lengths, targets


def joint_targets(length_m, spec, *, validate=True):
    if validate:
        lengths, targets = validate_geometry(spec)
    else:
        lengths = np.asarray(spec['leg_geometry']['length_m'], float)
        targets = np.asarray(spec['leg_geometry']['joint_targets_rad'], float)
    request = np.asarray(length_m, float)
    if request.shape != (2,) or not np.isfinite(request).all() or np.any(
            (request < lengths[0]-1e-9) | (request > lengths[-1]+1e-9)):
        raise ValueError('Leg length outside reachable table')
    return np.array([np.interp(request[0 if j < 2 else 1], lengths[:, 0 if j < 2 else 1],
                               targets[:, j]) for j in range(4)])


def action_lengths(action, spec):
    a = np.asarray(action, float)
    if a.shape != (2,) or not np.isfinite(a).all():
        raise ValueError('Two finite leg length actions required')
    g = spec['leg_geometry']
    nominal = np.asarray(g['nominal_length_m'])
    lengths = np.asarray(g['length_m'])
    a = np.clip(a, -1, 1)
    return nominal + a*np.where(a >= 0, lengths[-1]-nominal, nominal-lengths[0])


def generate_geometry(model_path, span_m=.008, samples=41):
    """Build two independent length->joint maps. Hold axle fore/aft offset at home.

    Length is the distance in the base XZ plane from the mean hip axis to axle.
    Solve both passive joints as well, continuing outwards from the home branch.
    MuJoCo are required only for generation, never on the Pi.
    """
    import hashlib
    import mujoco
    from pathlib import Path
    model = mujoco.MjModel.from_xml_path(str(model_path))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    mujoco.mj_forward(model, data)
    names = [('1腿大腿_joint','2腿大腿_joint','1腿小腿_joint','2腿小腿_joint','1腿轮_joint'),
             ('3大腿_joint','4大腿_joint','3小腿_joint','4小腿_joint','2腿轮_joint')]
    columns, target_columns, nominal_lengths = [], [], []
    peak_gap = 0.
    for side, ns in enumerate(names):
        ids = [model.joint(n).id for n in ns]
        qi = model.jnt_qposadr[ids[:4]]
        a, b = [model.site(f'closure_{side+1:03d}_{s}_site').id for s in ('a','b')]
        mujoco.mj_resetDataKeyframe(model, data, 0)
        mujoco.mj_forward(model, data)
        center = np.mean(data.xanchor[ids[:2]], axis=0)
        axle = data.xanchor[ids[4]].copy()
        dx = axle[0]-center[0]
        nominal = float(np.linalg.norm((axle-center)[[0,2]]))
        grid = np.linspace(nominal-span_m, nominal+span_m, samples)
        solutions = np.zeros((samples, 2))
        for indexes in (range(samples//2, samples), range(samples//2-1, -1, -1)):
            previous = np.zeros(4)
            for i in indexes:
                length = grid[i]
                z = center[2]-np.sqrt(length**2-dx**2)
                def residual(q):
                    data.qpos[qi] = q
                    mujoco.mj_forward(model, data)
                    return np.r_[(data.site_xpos[a]-data.site_xpos[b])[[0,2]],
                                 data.xanchor[ids[4]][[0,2]]-[axle[0],z]]
                q = previous.copy()
                for _ in range(50):
                    r = residual(q)
                    if np.max(np.abs(r)) < 1e-11:
                        break
                    jac = np.column_stack([(residual(q+np.eye(4)[j]*1e-6)-r)/1e-6 for j in range(4)])
                    delta = np.linalg.solve(jac, -r)
                    if np.linalg.norm(delta) > .1:
                        delta *= .1/np.linalg.norm(delta)
                    q += delta
                error = np.max(np.abs(residual(q)))
                gap = np.linalg.norm(data.site_xpos[a]-data.site_xpos[b])
                if (np.abs(q) > .5).any() or error > 1e-7 or gap > 1e-6:
                    raise ValueError(f'Unreachable leg geometry: side={side}, length={length}, error={error}')
                peak_gap = max(peak_gap, float(gap))
                solutions[i] = q[:2]
                previous = q
        columns.append(grid)
        target_columns.append(solutions)
        nominal_lengths.append(nominal)
    return {'definition': 'hip-axis midpoint to wheel axle distance in base XZ plane; axle X held at home',
            'side_order': ['right','left'], 'nominal_length_m': nominal_lengths,
            'length_m': np.stack(columns, axis=1).tolist(),
            'joint_targets_rad': np.concatenate(target_columns, axis=1).tolist(),
            'model_sha256': hashlib.sha256(Path(model_path).read_bytes()).hexdigest(),
            'maximum_solved_closure_gap_m': peak_gap}


def extend_geometry(model_path, original, span_m=.013):
    """Extend the same branch, retaining every original interpolation segment."""
    import hashlib
    from pathlib import Path
    if original['model_sha256'] != hashlib.sha256(Path(model_path).read_bytes()).hexdigest():
        raise ValueError('Cannot extend IK from a different physical model')
    old_lengths, old_targets = validate_geometry({'leg_geometry': original})
    expanded = generate_geometry(model_path, span_m=span_m, samples=131)
    lengths, targets = validate_geometry({'leg_geometry': expanded})
    if not np.allclose(expanded['nominal_length_m'], original['nominal_length_m'], atol=1e-12, rtol=0):
        raise ValueError('IK extension changed the nominal stance')
    if (lengths[0] >= old_lengths[0]).any() or (lengths[-1] <= old_lengths[-1]).any():
        raise ValueError('IK extension must expand both ends of both legs')
    low, high = lengths[:, 0] < old_lengths[0, 0]-1e-10, lengths[:, 0] > old_lengths[-1, 0]+1e-10
    expanded['length_m'] = np.vstack((lengths[low], old_lengths, lengths[high])).tolist()
    expanded['joint_targets_rad'] = np.vstack((targets[low], old_targets, targets[high])).tolist()
    expanded['maximum_solved_closure_gap_m'] = max(expanded['maximum_solved_closure_gap_m'],
                                                  original['maximum_solved_closure_gap_m'])
    validate_geometry({'leg_geometry': expanded})
    return expanded
