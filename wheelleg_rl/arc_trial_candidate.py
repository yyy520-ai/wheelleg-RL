"""Build and evaluate a profile-9 forward-left arc policy for a ground trial."""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import itertools
import json
import multiprocessing as mp
from pathlib import Path
import shutil
import subprocess
import sys

import numpy as np
import onnx
import torch

from robot_interface.observation import gyro_transform_digest, load_spec, observation_size
from robot_interface.policy_runtime import PolicyRuntime, hip_control_digest
from robot_link.ground_trial import GROUND_TRIAL_LIMITS
from .evaluate import evaluate
from .export_policy import DeterministicActor, OnnxAgent
from .leg_policy import load_run_policy, sha256
from .run_config import project_release, resolve_run, simulation_kwargs
from .train_length import validation_scenarios


TARGETS = ('full_forward_left_arc_stop','full_forward_left_arc_speed_first','full_forward_left_arc_yaw_first')
REGRESSIONS = ('stand','forward_stop','reverse_stop','full_forward_right_arc_stop',
               'full_reverse_right_arc_speed_first','response_forward_low','response_reverse_medium',
               'motion_heave','motion_sway','s_arc_stop')


class ArcActor(torch.nn.Module):
    def __init__(self, baseline, candidate, spec):
        super().__init__()
        self.baseline = DeterministicActor(baseline.policy)
        self.candidate = DeterministicActor(candidate.policy)
        fields = spec['observation_fields']
        self.width = len(fields)
        self.speed = fields.index('command_velocity_m_s')
        self.yaw = fields.index('command_yaw_rate_rad_s')
        self.motion = [fields.index(f'{side}_leg_reference_{suffix}')
                       for suffix in ('offset_m','velocity_m_s') for side in ('right','left')]

    def forward(self, observation):
        frame = observation[:,-self.width:]
        speed = frame[:,self.speed:self.speed+1].clamp(min=0.)
        yaw = frame[:,self.yaw:self.yaw+1].clamp(min=0.)
        motion = frame[:,self.motion].abs().sum(dim=1,keepdim=True).clamp(max=1.)
        enable = 1.-motion
        weight = (speed*8.).clamp(max=1.)*(yaw*3.).clamp(max=1.)*enable
        baseline = self.baseline(observation)
        learned = self.candidate(observation)[:,:2]
        # Mirrored wheel axes steer in the same motor direction. Fade with
        # either stick, and let the normal actor supply all leg targets.
        steering = .035*speed.clamp(max=1.)*yaw.clamp(max=1.)*enable
        wheels = baseline[:,:2]+weight*(learned-baseline[:,:2])+steering
        return torch.cat((wheels.clamp(-1.,1.),baseline[:,2:]),dim=1)


def write_json(path, data):
    path.write_text(json.dumps(data,indent=2,allow_nan=False)+'\n')


def export_actor(base, learned, out, spec):
    model = ArcActor(load_run_policy(base),load_run_policy(learned,'final_model.zip'),spec).eval()
    path = out/'policy.onnx'
    torch.onnx.export(model,torch.zeros((1,observation_size(spec))),str(path),
                      input_names=['observation'],output_names=['action'],opset_version=17,dynamo=False)
    graph = onnx.load(path)
    onnx.helper.set_model_props(graph,{
        'observation_schema':spec['observation_schema'],
        'action_schema':spec['action_schema'],
        'gyro_transform_sha256':gyro_transform_digest(spec),
        'hip_control_sha256':hip_control_digest(spec),
        'purpose':'profile9_forward_left_arc_trial',
    })
    onnx.checker.check_model(graph)
    onnx.save(graph,path)
    return model


def init_evaluator(base, out, spec):
    global agents, base_run, scenarios, settings
    agents = {
        'v7': OnnxAgent(PolicyRuntime(base/'deployment/policy.onnx',spec,hardware_profile=9)),
        'candidate': OnnxAgent(PolicyRuntime(out/'policy.onnx',spec,hardware_profile=9)),
    }
    base_run = base
    settings = simulation_kwargs(base,randomized=True)
    settings.update(wheel_stop_rad_s=GROUND_TRIAL_LIMITS['wheel_speed_stop_rad_s'],
                    wheel_torque_cap_nm=GROUND_TRIAL_LIMITS['wheel_torque_cap_nm'])
    scenarios = validation_scenarios(settings['episode_seconds'],extended=True,response=True,
                                     motion=True,dance=True,visible=True,turn_recovery=True,
                                     arc_precision=True,temporal_drive=True)


def trial(job):
    name, seed, controller = job
    report = evaluate(agents[controller],base_run/'model/robot.xml',base_run/'policy_spec.json',
                      seed=seed,episodes=1,drift_limit_m=.1,reset_options=scenarios[name],**settings)
    keys = ('horizon_success_rate','qualified_balance_rate','max_drift_m',
            'worst_final_5s_position_error_m','p95_max_heading_error_deg',
            'start_eligibility_rate','start_response_rate','p95_start_latency_s','p95_stop_latency_s',
            'worst_turn_release_peak_error_m','min_motion_both_wheels_contact_fraction')
    return dict(scenario=name,seed=seed,controller=controller,end_reasons=report['end_reasons'],
                **{key:report.get(key) for key in keys})


def validate(base, out, spec, seed_start, episodes, workers):
    groups = {}
    batches = (('left_arc',TARGETS,episodes),('regression',REGRESSIONS,max(4,episodes//2)))
    with ProcessPoolExecutor(max_workers=workers,mp_context=mp.get_context('fork'),
                             initializer=init_evaluator,initargs=(base,out,spec)) as pool:
        with (out/'trials.jsonl').open('x') as log:
            for label, names, count in batches:
                jobs = itertools.product(names,range(seed_start,seed_start+count),('v7','candidate'))
                for index, row in enumerate(pool.map(trial,jobs,chunksize=1),start=1):
                    groups.setdefault((row['scenario'],row['controller']),[]).append(row)
                    log.write(json.dumps(row,allow_nan=False)+'\n')
                    if index%(2*count)==0:
                        log.flush()
                        print(label,row['scenario'],index//(2*count),'/',len(names),flush=True)
    return groups


def summarize(groups):
    comparisons = {}
    failures = []
    for name in (*TARGETS,*REGRESSIONS):
        summary = {}
        for controller in ('v7','candidate'):
            rows=groups[name,controller]
            summary[controller] = {
                'episodes':len(rows),
                'completed':sum(row['horizon_success_rate']==1. for row in rows),
                'worst_parking_m':max(row['worst_final_5s_position_error_m'] for row in rows),
                'mean_parking_m':float(np.mean([row['worst_final_5s_position_error_m'] for row in rows])),
                'worst_path_m':max(row['max_drift_m'] for row in rows),
                'worst_heading_deg':max(row['p95_max_heading_error_deg'] for row in rows),
                'end_reasons':dict(sum((Counter(row['end_reasons']) for row in rows),Counter())),
            }
        base, candidate = summary['v7'], summary['candidate']
        summary['worst_parking_improvement'] = 1.-candidate['worst_parking_m']/max(1e-8,base['worst_parking_m'])
        comparisons[name] = summary
        if candidate['completed'] != candidate['episodes']:
            failures.append(name+':early_termination')
        if name in TARGETS and summary['worst_parking_improvement'] < .15:
            failures.append(name+':parking_improvement_below_15_percent')
        if candidate['worst_heading_deg'] > max(15.,base['worst_heading_deg']+1.):
            failures.append(name+':heading_regression')
        if candidate['worst_parking_m'] > base['worst_parking_m']+.01:
            failures.append(name+':parking_regression')
        if candidate['worst_path_m'] > base['worst_path_m']+.01:
            failures.append(name+':path_regression')
    return comparisons, failures


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--base',required=True)
    parser.add_argument('--learned',required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--seed-start',type=int,default=961000)
    parser.add_argument('--episodes',type=int,default=12)
    parser.add_argument('--workers',type=int,default=12)
    args = parser.parse_args()
    if args.episodes < 4 or not 1 <= args.workers <= 16:
        parser.error('Use at least four episodes and 1–16 workers')
    base, learned = resolve_run(args.base),resolve_run(args.learned)
    spec = load_spec(base/'policy_spec.json')
    if spec['hardware_profile'] != 9 or spec != load_spec(learned/'policy_spec.json'):
        parser.error('Both actors need the same profile-9 contract')
    if sha256(base/'model/robot.xml') != sha256(learned/'model/robot.xml'):
        parser.error('Both actors need the same robot model')
    torch.set_num_threads(1)
    out = args.output.resolve()
    out.mkdir(parents=True,exist_ok=False)
    shutil.copy2(base/'policy_spec.json',out/'policy_spec.json')
    actor = export_actor(base,learned,out,spec)
    runtime = PolicyRuntime(out/'policy.onnx',spec,hardware_profile=9)
    rng = np.random.default_rng(35821)
    for _ in range(128):
        observation = rng.uniform(-1.,1.,(1,observation_size(spec))).astype(np.float32)
        observation[:,-len(spec['observation_fields'])+29:-1] = 0.
        with torch.inference_mode():
            expected = actor(torch.from_numpy(observation)).numpy()
        actual, _ = runtime.infer(observation)
        np.testing.assert_allclose(actual,expected,atol=1e-5,rtol=1e-5)
    del runtime
    groups = validate(base,out,spec,args.seed_start,args.episodes,args.workers)
    comparisons, failures = summarize(groups)
    grade = 'forward_left_arc_sim_candidate' if not failures else 'arc_trial_comparison_incomplete'
    fingerprints = {name+'_sha256':sha256(out/name) for name in ('policy.onnx','policy_spec.json')}
    config = json.loads((base/'deployment/ground_config.json').read_text())
    config['release'] = project_release()
    config['policy'].update(onnx_sha256=fingerprints['policy.onnx_sha256'],
                            spec_sha256=fingerprints['policy_spec.json_sha256'])
    write_json(out/'assessment.json',dict(grade=grade,hardware_tested=False,seed_start=args.seed_start,
        baseline_checkpoint_sha256=sha256(base/'best_model.zip'),
        learned_checkpoint_sha256=sha256(learned/'final_model.zip'),
        scenarios=comparisons,failures=failures))
    write_json(out/'acceptance.json',dict(schema='wheelleg_sim_acceptance_v1',grade=grade,
         hardware_tested=False,onnx_sha256=config['policy']['onnx_sha256'],
         spec_sha256=config['policy']['spec_sha256']))
    write_json(out/'ground_config.json',config)
    if not failures:
        subprocess.run([sys.executable,'-m','robot_link.make_ground_bundle','--output',
                        str(out/f"upper-{config['release']}.zip"),'--policy-dir',str(out),
                        '--config',str(out/'ground_config.json')],check=True)
    print(json.dumps(dict(report=str(out/'assessment.json'),failures=failures)),flush=True)
    return int(bool(failures))


if __name__ == '__main__':
    raise SystemExit(main())
