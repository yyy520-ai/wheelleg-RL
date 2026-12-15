"""Train wheel torque + two leg lengths, with PD joints and temporal velocity commands."""
import argparse
import json
from pathlib import Path
import shutil
import subprocess
import sys
import time

import gymnasium as gym
from stable_baselines3.common.monitor import Monitor
import numpy as np
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.vec_env import DummyVecEnv, SubprocVecEnv

from robot_interface.observation import load_spec, observation_size
from robot_interface.leg_geometry import generate_geometry
from .env import PROJECT, WheelLegBalanceEnv, DEFAULT_MODEL
from .joint_policy import LegLengthPolicy, initialize_actor, initialize_critic
from .leg_policy import load_run_policy, sha256

from .evaluate import evaluate
from .motion_response import response_guard, response_score, dance_preservation_guard



class TrainingRewardScale(gym.RewardWrapper):
    """Scale PPO targets only; the inner Monitor records physical-task rewards."""
    def __init__(self, env, scale):
        super().__init__(env)
        if not np.isfinite(scale) or scale <= 0:
            raise ValueError('Training reward scale must be finite and positive')
        self.scale = float(scale)

    def reward(self, reward):
        return float(reward)*self.scale

def factory(run, settings, rank, reward_scale=1.):
    def create():
        environment=WheelLegBalanceEnv(model_path=run/'model/robot.xml',
                                       spec_path=run/'policy_spec.json', **settings)
        if settings.get('domain_randomization'):
            environment.set_robustness(0.)
        monitor = Monitor(environment,str(run/f'worker-{rank}.monitor.csv'))
        return TrainingRewardScale(monitor, reward_scale)
    return create

def score(report):
    # Preserve balance first, then reduce tail and average drift. A few extra
    # threshold passes must not conceal much worse drift in the remaining trials.
    return (report['horizon_success_rate'], int(report['qualified_balance_rate'] == 1.),
            -report.get('p95_max_drift_m', report['mean_max_drift_m']),
            -report['mean_max_drift_m'], report['qualified_balance_rate'],
            -report['mean_torque_saturation_fraction'], report['mean_return'])

def training_device(value):
    """Require the requested accelerator; never silently fall back to CPU."""
    device = torch.device(value)
    if device.type == 'cpu':
        return device
    if device.type != 'cuda':
        raise ValueError('Use --device cuda, cuda:N, or cpu')
    if not torch.cuda.is_available():
        raise ValueError('CUDA unavailable in this Python environment. Use the project GPU environment, '
                         'or explicitly select --device cpu.')
    # Check allocation and execution before creating any run directory/workers.
    torch.zeros(1, device=device).add_(1).cpu()
    return device


def validation_scenarios(duration, *, extended=False, max_speed=.15, max_yaw_rate=.5, response=False, motion=False, dance=False):
    """The same motion commands are used for selection, holdout and ONNX checks."""
    scenarios = {'stand': None,
                 'forward_stop': {'command_schedule_s': [[0., 0.], [duration*.2, .1], [duration*.6, 0.]]},
                 'reverse_stop': {'command_schedule_s': [[0., 0.], [duration*.2, -.1], [duration*.6, 0.]]}}
    for name, speed, yaw in (('left_stop',0.,.35),('right_stop',0.,-.35),
                             ('forward_arc_stop',.1,.35),('reverse_arc_stop',-.1,-.35),
                             ('forward_right_arc_stop',.1,-.35),('reverse_left_arc_stop',-.1,.35)):
        scenarios[name] = {'command_schedule_s':[[0.,0.],[duration*.2,speed],[duration*.6,0.]],
                           'yaw_schedule_s':[[0.,0.],[duration*.2,yaw],[duration*.6,0.]]}
    if extended:
        for name,speed,yaw in (
                ('full_forward_stop',max_speed,0.),('full_reverse_stop',-max_speed,0.),
                ('full_left_stop',0.,max_yaw_rate),('full_right_stop',0.,-max_yaw_rate),
                ('full_forward_left_arc_stop',max_speed,max_yaw_rate),
                ('full_forward_right_arc_stop',max_speed,-max_yaw_rate),
                ('full_reverse_left_arc_stop',-max_speed,max_yaw_rate),
                ('full_reverse_right_arc_stop',-max_speed,-max_yaw_rate)):
            scenarios[name]={'command_schedule_s':[[0.,0.],[duration*.2,speed],[duration*.6,0.]],
                             'yaw_schedule_s':[[0.,0.],[duration*.2,yaw],[duration*.6,0.]]}
        scenarios['speed_reversal']={'command_schedule_s':[[0.,0.],[duration*.2,.1],
                                        [duration*.4,-.1],[duration*.6,0.]]}
        scenarios['yaw_reversal']={'yaw_schedule_s':[[0.,0.],[duration*.2,.35],
                                      [duration*.4,-.35],[duration*.6,0.]]}
    if response:
        for name, speed in (('forward_low',.03),('reverse_low',-.03),
                            ('forward_medium',.06),('reverse_medium',-.06)):
            # Two short commands separated by a long rest, then a full parking tail.
            scenarios['response_'+name] = {'command_schedule_s':[
                [0.,0.],[duration*.2,speed],[duration*.2+min(1.,duration*.05),0.],
                [duration*.5,speed],[duration*.5+min(1.5,duration*.075),0.]]}
    if motion:
        amplitude = .005 if dance else .002
        for mode in ('heave','sway'):
            scenarios['motion_'+mode]={'leg_motion':{'mode':mode,'amplitude_m':amplitude,
                'period_s':6.,'duration_s':18.}}
            if extended:
                scenarios['motion_'+mode+'_range']={'leg_motion':{'mode':mode,'amplitude_m':.005 if dance else .003,
                    'period_s':8. if dance else 4.,'duration_s':20.}}
                if dance:
                    scenarios['motion_'+mode+'_small']={'leg_motion':{'mode':mode,'amplitude_m':.003,
                        'period_s':6.,'duration_s':18.}}
        if extended:
            scenarios['motion_sway_cancel']={'leg_motion':{'mode':'sway','amplitude_m':amplitude,
                'period_s':6.,'duration_s':18.},'motion_cancel_at_s':12.}
            for name,speed in (('forward',.03),('reverse',-.03)):
                scenarios['motion_heave_'+name]={'leg_motion':{'mode':'heave','amplitude_m':amplitude,
                    'period_s':6.,'duration_s':18.},
                    'command_schedule_s':[[0.,0.],[8.,speed],[20.,0.]]}
    return scenarios


def validation(model, run, settings, episodes, seed, workers, progress=True, extended=False, response=False):
    """Paired-seed standing, driving, turning and stopping checks."""
    spec=load_spec(run/'policy_spec.json')
    from robot_interface.leg_motion import is_dance
    scenarios = validation_scenarios(settings['episode_seconds'],extended=extended,
        max_speed=spec['velocity_command']['max_m_s'],max_yaw_rate=spec['yaw_command']['max_rad_s'],
        response=response,motion=bool(spec.get('leg_motion')),dance=is_dance(spec))
    reports = {}
    for name, options in scenarios.items():
        reports[name] = evaluate(model, run/'model/robot.xml', run/'policy_spec.json',
            episodes=episodes, seed=seed, workers=workers, drift_limit_m=.1,
            progress=progress, progress_label=name, reset_options=options, **settings)
    rank = driving_score(reports)
    return reports, rank


def driving_score(reports):
    """Compare position, heading and speed on their own acceptance scales."""
    errors={name:max(r['p95_max_drift_m']/.1,r['p95_max_heading_error_deg']/15.,
                r['mean_rms_tracking_speed_error_m_s']/.03) for name,r in reports.items()}
    stand_pass=reports['stand']['qualified_balance_rate']==1.
    return (min(r['horizon_success_rate'] for r in reports.values()),
            int(stand_pass),0. if stand_pass else -errors['stand'],
            min(r['qualified_balance_rate'] for r in reports.values()),
            -max(errors.values()),-float(np.mean(list(errors.values()))),*score(reports['stand']))


def apply_exploration_floor(policy, initial, final, progress):
    """Bound wheel sampling noise before collecting a rollout, never during PPO."""
    if initial is None:
        return
    floor = initial+(final-initial)*min(1.,max(0.,progress))
    with torch.no_grad():
        policy.log_std[:2].clamp_(min=float(np.log(floor)))


def schedule_progress(step_fraction, elapsed, max_train_hours=None):
    """Finish exploration/LR decay when either steps or the training clock ends."""
    clock_fraction=elapsed/(max_train_hours*3600) if max_train_hours is not None else 0.
    return min(1.,max(0.,step_fraction,clock_fraction))


def parking_baseline_comparison(selected, run, settings, args, reports):
    """Compare the initial actor on the same held-out seeds and unchanged physics."""
    initial=load_run_policy(run,'initial_model.zip')
    a,b=initial.policy.state_dict(),selected.policy.state_dict()
    actor_keys=[k for k in a if k.startswith(('mlp_extractor.wheel_net.','mlp_extractor.hip_net.','action_net.'))]
    same_actor=bool(actor_keys) and all(torch.equal(a[k],b[k]) for k in actor_keys)
    motion='motion_heave' in reports
    from robot_interface.leg_motion import is_dance
    scenarios=validation_scenarios(settings['episode_seconds'],response=True,motion=motion,
        dance=is_dance(load_spec(run/'policy_spec.json')))
    rows={}
    metrics=('horizon_success_rate','qualified_balance_rate','mean_max_drift_m','max_drift_m',
             'worst_final_5s_position_error_m','mean_rms_tracking_speed_error_m_s',
             'start_eligibility_rate','start_response_rate','p95_start_latency_s','p95_stop_latency_s',
             'worst_motion_length_rmse_m','worst_motion_roll_rmse_deg',
             'min_motion_amplitude_ratio','max_motion_amplitude_ratio')
    for name in ('stand','forward_stop','reverse_stop',*(n for n in scenarios if n.startswith(('response_','motion_')))):
        old=reports[name] if same_actor else evaluate(initial,run/'model/robot.xml',run/'policy_spec.json',
            episodes=args.holdout_episodes,seed=args.holdout_seed,workers=args.eval_envs,drift_limit_m=.1,
            progress=True,progress_label='baseline_'+name,reset_options=scenarios[name],**settings)
        rows[name]={'initial':old,'selected':{k:reports[name].get(k) for k in metrics}}
    result={'same_actor_as_initial':same_actor,'evaluation_seed_start':args.holdout_seed,
            'episodes_per_scenario':args.holdout_episodes,'hardware_tested':False,'scenarios':rows}
    if is_dance(load_spec(run/'policy_spec.json')):
        paired = {name: reports[name] for name in rows}
        baseline = {name: row['initial'] for name, row in rows.items()}
        failures = response_guard(paired, baseline)+dance_preservation_guard(paired, baseline)
        result.update(baseline_preservation_passed=not failures, baseline_preservation_failures=failures)
    (run/'parking-comparison.json').write_text(json.dumps(result,indent=2)+'\n')
    print('PARKING_PAIRED_COMPARISON '+json.dumps({'same_actor_as_initial':same_actor,
        'scenarios':{n:{'initial_final_error_m':r['initial']['worst_final_5s_position_error_m'],
                        'selected_final_error_m':r['selected']['worst_final_5s_position_error_m']}
                     for n,r in rows.items()}}),flush=True)
    return result


class LengthValidation(BaseCallback):
    def __init__(self, run, settings, args):
        super().__init__()
        self.run, self.settings, self.args = run, settings, args
        self.next_at = args.eval_interval
        self.best = None
        self.response_baseline = None
        self.history = []
        self.last_validated = None
        self.stage = None
        self.started = time.perf_counter()
        self.time_budget_reached = False

    def _on_rollout_start(self):
        progress = schedule_progress(self.num_timesteps/self.args.steps,time.perf_counter()-self.started,
                                     getattr(self.args,'max_train_hours',None))
        if self.args.robust:
            scales=self.training_env.env_method('set_robustness',progress)
            self.logger.record('train/domain_scale',scales[0])
        apply_exploration_floor(self.model.policy,self.args.wheel_std_start,self.args.wheel_std_end,progress)
        self.logger.record('train/wheel_std',float(self.model.policy.log_std[:2].exp().mean().item()))
        self.logger.record('train/command_weight_abs_max',
                           float(self.model.policy.action_net.command.weight.detach().abs().max().item()))
        fraction = self.args.curriculum_start+(1.-self.args.curriculum_start)*progress
        stages = self.training_env.env_method('set_curriculum',fraction)
        if stages[0] != self.stage:
            self.stage = stages[0]
            print('CURRICULUM '+json.dumps({'stage':self.stage,'timesteps':self.num_timesteps,
                                            'progress':round(fraction,4)}),flush=True)

    def _on_rollout_end(self):
        elapsed = time.perf_counter()-self.started
        remaining = elapsed/max(1,self.num_timesteps)*max(0,self.args.steps-self.num_timesteps)
        hours=getattr(self.args,'max_train_hours',None)
        if hours is not None:
            remaining=min(remaining,max(0.,hours*3600-elapsed))
        progress=schedule_progress(self.num_timesteps/self.args.steps,elapsed,hours)
        print(f'TRAIN_PROGRESS {self.num_timesteps}/{self.args.steps} '
              f'{100*progress:.1f}% stage={self.stage} '
              f'elapsed={elapsed/3600:.2f}h estimated_remaining={remaining/3600:.2f}h',flush=True)

    def _on_step(self):
        hours = getattr(self.args,'max_train_hours',None)
        if hours is not None and time.perf_counter()-self.started >= hours*3600:
            self.time_budget_reached = True
            print('TRAIN_TIME_BUDGET_REACHED '+str(self.num_timesteps),flush=True)
            return False
        # The final model is checked after its optimizer update in main().
        if self.num_timesteps >= self.next_at and self.num_timesteps < self.args.steps:
            self.next_at += self.args.eval_interval
            self.validate()
        return True

    def validate(self):
        reports, rank = validation(self.model, self.run, self.settings, self.args.eval_episodes,
                                   getattr(self.args,'eval_seed',41000), self.args.eval_envs,
                                   response=self.args.response_training)
        rejected = []
        if self.args.response_training:
            if self.response_baseline is None:
                self.response_baseline = reports
            rejected = response_guard(reports,self.response_baseline)
            if getattr(self.args,'dance_training',False):
                rejected += dance_preservation_guard(reports, self.response_baseline)
            if getattr(self.args,'parking_training',False):
                parking = [r['worst_final_5s_position_error_m'] for name,r in reports.items()
                           if name in ('forward_stop','reverse_stop') or name.startswith('response_')]
                rank = (*rank[:3],-max(parking),-float(np.mean(parking)),*response_score(reports),*rank[3:])
            else:
                rank = (*rank[:3],*response_score(reports),*rank[3:])
        if getattr(self.args,'motion_training',False):
            # Keep the paired standing/parking guards; among safe actors select
            # actual reference tracking, never return alone or a static stance.
            moving=[r for n,r in reports.items() if n.startswith('motion_')]
            for name,r in reports.items():
                if name.startswith('motion_'):
                    continue
                old=self.response_baseline[name]
                for metric,floor,allowance in (('p95_max_drift_m',.1,.01),
                        ('p95_max_heading_error_deg',15.,1.),('mean_rms_tracking_speed_error_m_s',.03,.002)):
                    if r[metric]>max(floor,old[metric]+allowance):
                        rejected.append(name+':motion_preservation_'+metric)
            motion_score=(-max(r.get('worst_motion_length_rmse_m',1.) for r in moving),
                          -max(r.get('worst_motion_roll_rmse_deg',180.) for r in moving))
            rank=(*rank[:3],*motion_score,*rank[3:])
        self.model.save(self.run/'latest_model.zip')
        if self.best is None or (not rejected and rank > self.best):
            self.best = rank
            self.model.save(self.run/'best_model.zip')
            (self.run/'best-validation.json').write_text(json.dumps(reports, indent=2)+'\n')
        row = {'timesteps': self.model.num_timesteps, 'score': rank, 'selection_rejected':rejected,
               'scenarios': {name: {k:v for k,v in r.items() if k != 'trials'} for name,r in reports.items()}}
        self.history.append(row)
        self.last_validated = self.model.num_timesteps
        (self.run/'training-history.json').write_text(json.dumps(self.history, indent=2)+'\n')
        print('LENGTH_VALIDATION '+json.dumps(row), flush=True)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run-dir', type=Path, required=True)
    p.add_argument('--from-scratch', action='store_true', help='Train new actors without a saved checkpoint')
    p.add_argument('--init-run',type=Path,help='Initialize both actors; critic stays fresh unless --init-critic; optimizer always fresh')
    p.add_argument('--init-checkpoint',choices=('best_model.zip','final_model.zip','latest_model.zip'),default='best_model.zip')
    p.add_argument('--init-critic',action='store_true',help='Also inherit values if observation/reward contracts match exactly')
    p.add_argument('--parking-training',action='store_true',help='Position-aware braking/hold rewards and sustained drive-stop episodes; implies response training')
    p.add_argument('--motion-training',action='store_true',help='Train smooth heave/sway references and residual leg actions; implies parking training')
    p.add_argument('--dance-training',action='store_true',help='Train +/-5 mm motions with extended IK and the v2 fixed residual span; implies motion training')
    p.add_argument('--max-train-hours',type=float,help='Wall-clock budget for initial/development validation and learning; independent holdout/export run afterward')
    p.add_argument('--response-training',action='store_true',help='Short low-speed pulses, transient tracking reward and baseline stand/stop guards')
    p.add_argument('--robust',action='store_true',help='Train with small assumed mass, CoM and IMU uncertainty ranges')
    p.add_argument('--curriculum-start',type=float,default=0.,help='Start at this curriculum progress; .6 starts mixed driving')
    p.add_argument('--history-frames', type=int, choices=range(5,11), default=5)
    p.add_argument('--rc-channel', type=int, choices=range(5), default=1, help='DBUS centered raw channel index, default ch[1]')
    p.add_argument('--rc-sign', type=int, choices=(-1,1), default=1)
    p.add_argument('--yaw-rc-channel',type=int,choices=range(5),default=0)
    p.add_argument('--yaw-rc-sign',type=int,choices=(-1,1),default=1)
    p.add_argument('--max-speed', type=float, default=.15)
    p.add_argument('--max-yaw-rate',type=float,default=.5)
    p.add_argument('--export-on-complete',action='store_true',help='After holdout, verify ONNX and create upper-pd-drive.zip')
    p.add_argument('--export-validation-episodes',type=int,default=4)
    p.add_argument('--steps', type=int, default=2097152)
    p.add_argument('--envs', type=int, default=8)
    p.add_argument('--device', default='cuda')
    p.add_argument('--seed', type=int, default=20261211)
    p.add_argument('--learning-rate', type=float, default=3e-5)
    p.add_argument('--final-learning-rate',type=float,help='Linearly decay learning rate to this value')
    p.add_argument('--wheel-std-start',type=float,help='Wheel action exploration floor at start; e.g. .03 (0.084 Nm)')
    p.add_argument('--wheel-std-end',type=float,help='Decay the exploration floor to this value; defaults to start')
    p.add_argument('--n-steps', type=int, default=1024)
    p.add_argument('--batch-size', type=int, default=256)
    p.add_argument('--episode-seconds', type=float, default=30.)
    p.add_argument('--eval-episodes', type=int, default=8)
    p.add_argument('--eval-seed',type=int,default=41000,help='First paired development seed; use a fresh block for a new iteration')
    p.add_argument('--holdout-episodes', type=int, default=16)
    p.add_argument('--holdout-seed',type=int,default=81000)
    p.add_argument('--eval-envs', type=int, default=4)
    p.add_argument('--eval-interval', type=int, default=262144)
    args = p.parse_args(argv)
    if args.dance_training:
        args.motion_training = True
    if args.motion_training:
        args.parking_training = True
    if args.parking_training:
        args.response_training = True
    if args.motion_training and args.episode_seconds < 30:
        p.error('Motion training requires episodes at least 30 seconds for entry, motion and recovery')
    if args.max_train_hours is not None and (not np.isfinite(args.max_train_hours) or args.max_train_hours <= 0):
        p.error('--max-train-hours must be finite and positive')
    if (min(args.steps,args.eval_episodes,args.holdout_episodes,args.eval_interval,args.export_validation_episodes) < 1 or
            not 1 <= args.envs <= 16 or not 1 <= args.eval_envs <= 16 or args.n_steps < 2 or
            args.batch_size < 2 or args.n_steps*args.envs % args.batch_size or
            not np.isfinite(args.max_speed) or not .1 <= args.max_speed <= .2 or
            not np.isfinite(args.max_yaw_rate) or not .35 <= args.max_yaw_rate <= 1. or
            args.rc_channel == args.yaw_rc_channel or
            not np.isfinite(args.curriculum_start) or not 0 <= args.curriculum_start <= 1 or
            (args.from_scratch and args.init_run is not None) or
            (args.init_critic and args.init_run is None) or
            not np.isfinite(args.episode_seconds) or not .1 <= args.episode_seconds <= 120 or
            not np.isfinite(args.learning_rate) or not 0 < args.learning_rate <= .001):
        p.error('Invalid training parameters')
    if args.final_learning_rate is not None and (not np.isfinite(args.final_learning_rate) or
            not 0 < args.final_learning_rate <= args.learning_rate):
        p.error('Final learning rate must be positive and no greater than the initial rate')
    if args.wheel_std_end is None:
        args.wheel_std_end = args.wheel_std_start
    if ((args.wheel_std_start is None and args.wheel_std_end is not None) or
            (args.wheel_std_start is not None and (not np.isfinite(args.wheel_std_start) or
             not np.isfinite(args.wheel_std_end) or not 0 < args.wheel_std_end <= args.wheel_std_start <= .08))):
        p.error('Wheel exploration requires 0 < end <= start <= .08')
    torch.set_num_threads(1)
    device = training_device(args.device)
    torch.manual_seed(args.seed)
    if args.from_scratch and args.init_run is not None:
        p.error('Choose --init-run or --from-scratch, not both')
    if not args.from_scratch and args.init_run is None:
        p.error('Supply --init-run checkpoints/latest or explicitly use --from-scratch')
    source_run=args.init_run.resolve() if args.init_run is not None else None
    if source_run is not None:
        if not (source_run/args.init_checkpoint).is_file():
            p.error('Initialization checkpoint missing')
        source_config=json.loads((source_run/'config.json').read_text())
        if source_config.get('model_sha256') != sha256(DEFAULT_MODEL):
            p.error('Initialization model geometry/physics differs from the current scene')
    settings = dict(wheel_friction='measured', wheel_torque_cap_nm=.8, wheel_armature=.0044,
                    control_delay='measured', extra_delay_ms=(0,15), wheel_torque_gain=(.8,1.25),
                    wheel_backlash_deg=(0.,1.5))
    run = args.run_dir.resolve()
    run.mkdir(parents=True, exist_ok=False)
    (run/'model').mkdir()
    # The current calibrated scene is the sole training model.
    import xml.etree.ElementTree as ET
    shutil.copy2(DEFAULT_MODEL, run/'model/robot.xml')
    for mesh in ET.parse(DEFAULT_MODEL).findall('./asset/mesh'):
        name = mesh.get('file')
        dest = run/'model'/name
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(DEFAULT_MODEL.parent/name, dest)
    friction_path = settings.pop('wheel_friction_params', None)
    if not friction_path:
        from .wheel_friction import DEFAULT_PARAMS
        friction_path = DEFAULT_PARAMS
    shutil.copy2(friction_path, run/'wheel-friction.json')
    settings['wheel_friction_params'] = str(run/'wheel-friction.json')
    settings.update(episode_seconds=args.episode_seconds, heading_penalty=3., drift_penalty=20.,
                    action_rate_penalty=2., hip_action_rate_penalty=4., hip_pose_penalty=.1,
                    position_reward_weight=2., position_reward_scale_m=.05, position_reward_mode='inverse_distance',
                    stillness_reward_weight=1., stillness_speed_scale_m_s=.03,
                    recenter_reward_weight=5., reward_gamma=.999, travel_limit_m=1.)
    settings.update(tracking_reward_weights=[4.,2.,1.],tracking_reward_scales=[.04,.15,.15])
    if args.response_training:
        settings['response_reward_weight'] = 4.
        settings.update(stillness_reward_weight=2.,stillness_speed_scale_m_s=.02)
    if args.parking_training:
        settings.update(parking_velocity_gain=1.,parking_return_speed_m_s=.03,
                        parking_hold_reward_weight=2.,parking_outward_penalty=1.)
    if args.robust:
        settings['domain_randomization']={'base_mass_scale':[.95,1.05],'base_com_x_m':[-.003,.003],
            'imu_pitch_bias_deg':[-.5,.5],'gyro_bias_rad_s':[-.005,.005]}
    spec = load_spec(PROJECT/'robot_interface/policy_spec_v9_drive.json')
    spec['history_frames'] = args.history_frames
    spec['velocity_command'].update(max_m_s=args.max_speed, rc_channel=args.rc_channel, rc_sign=args.rc_sign)
    spec['yaw_command'].update(max_rad_s=args.max_yaw_rate,rc_channel=args.yaw_rc_channel,rc_sign=args.yaw_rc_sign)
    spec['observation_scale'][25:27] = [1/args.max_speed,1/args.max_yaw_rate]
    spec['leg_geometry'] = generate_geometry(run/'model/robot.xml')
    if args.dance_training:
        from robot_interface.leg_geometry import extend_geometry
        if source_run is not None:
            original = load_spec(source_run/'policy_spec.json')['leg_geometry']
            from robot_interface.leg_motion import is_dance
            spec['leg_geometry'] = (original if is_dance(load_spec(source_run/'policy_spec.json'))
                                    else extend_geometry(run/'model/robot.xml', original))
        else:
            spec['leg_geometry'] = extend_geometry(run/'model/robot.xml', spec['leg_geometry'])
    if args.motion_training:
        from robot_interface.leg_motion import enable_motion
        spec=enable_motion(spec, dance=args.dance_training)
        settings.update(motion_tracking_weight=4.,motion_roll_weight=1.)
    (run/'policy_spec.json').write_text(json.dumps(spec, ensure_ascii=False, indent=2)+'\n')
    # Save all evaluation physics. Command sampling is training-only.
    config = {**settings, 'training_mode':'pd_leg_length_history', 'hardware_profile':9,
              'trainable_action_dimensions':4, 'history_frames':args.history_frames,
              'wheel_action_multiplier':.6, 'model_sha256':sha256(run/'model/robot.xml'),
              'neural_command_skip':True,
              'wheel_exploration_floor':{'start':args.wheel_std_start,'end':args.wheel_std_end},
              'qualification_drift_limit_m':.1,
              'actor_initialization':{'source_run':str(source_run),'checkpoint':args.init_checkpoint,
                  'sha256':sha256(source_run/args.init_checkpoint),'critic_reset':not args.init_critic,'optimizer_reset':True} if source_run else None,
              'wheel_armature_kg_m2':settings['wheel_armature'],
              'wheel_friction':{'eval':'measured','local_params':'wheel-friction.json',
                                'params_sha256':sha256(run/'wheel-friction.json')},
              'actuator_randomization':{k:settings[k] for k in ('extra_delay_ms','wheel_torque_gain','wheel_backlash_deg')},
              'training_reward_scale':.01, 'reward_version':('leg_dance_reference_v2' if args.dance_training else 'leg_motion_reference_v1' if args.motion_training else 'drive_parking_reference_v5' if args.parking_training else 'drive_response_settle_v4' if args.response_training else 'drive_tracking_odometry_v2'),
              'dance_training':args.dance_training,
              'motion_training':args.motion_training, 'training_motion_probability':.5 if args.motion_training else 0.,
              'response_training':args.response_training, 'parking_training':args.parking_training,
              'training_reset_pitch_deg':3.,'training_reset_forward_speed_m_s':.02,
              'training_reset_position_range_m':.05,'training_stand_probability':.25 if args.response_training else .2,
              'training_pulse_probability':.4 if args.parking_training else .65 if args.response_training else 0.,
              'training_brake_probability':.5 if args.parking_training else 0.,
              'braking_curriculum':{'speed_m_s':[.06,args.max_speed],'drive_seconds':[2.,5.],
                  'rest_seconds':[3.,6.]} if args.parking_training else None,
              'response_curriculum':{'initial_rest_s':5.,'pulse_speed_m_s':[.025,.08],
                  'pulse_seconds':[1.,2.5],'rest_seconds':[2.,4.]} if args.response_training else None,
              'domain_range_provenance':'engineering assumptions, not measured calibration' if args.robust else None,
              'domain_curriculum':{'initial_scale':.25,'full_at_training_fraction':.5} if args.robust else None,
              'command_curriculum':{'hold_seconds':[3.,12.],'mixed_probabilities':{'stand':.25,'straight':.3,'turn':.25,'arc':.2}},
              'arguments':vars(args)|{'run_dir':str(run),'init_run':str(source_run) if source_run else None}, 'hardware_tested':False}
    (run/'config.json').write_text(json.dumps(config, indent=2)+'\n')
    training = dict(settings, command_max_m_s=args.max_speed,command_max_yaw_rad_s=args.max_yaw_rate,
                    reset_pitch_deg=3., reset_forward_speed_m_s=.02,
                    reset_position_range_m=.05,training_stand_probability=config['training_stand_probability'],
                    training_pulse_probability=config['training_pulse_probability'],
                    training_brake_probability=config['training_brake_probability'])
    if args.motion_training:
        training['training_motion_probability']=config['training_motion_probability']
    factories = [factory(run, training, rank, .01) for rank in range(args.envs)]
    env = DummyVecEnv(factories) if args.envs == 1 else SubprocVecEnv(factories, start_method='spawn')
    env.seed(args.seed)
    rate_started=time.perf_counter()
    rate=(args.learning_rate if args.final_learning_rate is None else
          lambda remaining:args.final_learning_rate+(args.learning_rate-args.final_learning_rate)*
          (1.-schedule_progress(1.-remaining,time.perf_counter()-rate_started,args.max_train_hours)))
    model = PPO(LegLengthPolicy, env, device=device, verbose=1, seed=args.seed, n_steps=args.n_steps,
                batch_size=args.batch_size, learning_rate=rate, gamma=.999, gae_lambda=.999,
                clip_range=.1, policy_kwargs={'log_std_init':np.log(.03), 'ortho_init':False,'command_skip':True,
                                             'frame_width':len(spec['observation_fields'])})
    with torch.no_grad():
        model.policy.log_std[:2].fill_(np.log(.01))
    if source_run is not None:
        initialize_actor(model,source_run,spec,args.init_checkpoint)
        if args.init_critic:
            initialize_critic(model,source_run,spec,config,args.init_checkpoint)
        print('ACTOR_INITIALIZED '+json.dumps(config['actor_initialization']),flush=True)
    apply_exploration_floor(model.policy,args.wheel_std_start,args.wheel_std_end,0.)
    print('TRAINING_DEVICE '+json.dumps({'device':str(device),'simulation_device':'cpu',
        'gpu_name':torch.cuda.get_device_name(device) if device.type=='cuda' else None,
        'observation_size':observation_size(spec),'actions':4,'history_frames':args.history_frames}), flush=True)
    model.save(run/'initial_model.zip')
    callback = LengthValidation(run, settings, args)
    callback.init_callback(model)
    started, status = time.perf_counter(), 'interrupted'
    try:
        callback.validate()
        model.learn(total_timesteps=args.steps, callback=callback)
        # The last scheduled check occurs before the final PPO optimizer update.
        callback.validate()
        status = 'complete'
    except KeyboardInterrupt:
        print('Training interrupted; checkpoint saved.', flush=True)
    except Exception:
        status = 'failed'
        raise
    finally:
        model.save(run/'final_model.zip')
        env.close()
        (run/'training-result.json').write_text(json.dumps({'status':status,'timesteps':model.num_timesteps,
            'wall_seconds':time.perf_counter()-started,'hardware_tested':False,
            'completion_reason':'training_time_budget' if callback.time_budget_reached else 'steps_complete',
            'requested_timesteps':args.steps,'max_train_hours':args.max_train_hours},indent=2)+'\n')
    if status != 'complete': return 130
    selected = load_run_policy(run)
    report, _ = validation(selected, run, settings, args.holdout_episodes, args.holdout_seed, args.eval_envs,extended=True,response=args.response_training)
    (run/'holdout.json').write_text(json.dumps(report,indent=2)+'\n')
    comparison = {}
    if args.parking_training:
        comparison = parking_baseline_comparison(selected,run,settings,args,report)
    from .acceptance import assess
    assessment=assess(report,sha256(run/'best_model.zip'),validation_scenarios(args.episode_seconds,
        extended=True,max_speed=args.max_speed,max_yaw_rate=args.max_yaw_rate,response=args.response_training,
        motion=args.motion_training,dance=args.dance_training),
        baseline_preserved=comparison.get('baseline_preservation_passed',True))
    (run/'acceptance.json').write_text(json.dumps(assessment,indent=2)+'\n')
    print('CANDIDATE_ASSESSMENT '+json.dumps(assessment),flush=True)
    for name,row in report.items():
        print('HOLDOUT_SUMMARY '+name+' '+json.dumps({key:row[key] for key in
            ('horizon_success_rate','qualified_balance_rate','p95_max_drift_m',
             'p95_max_heading_error_deg','mean_rms_tracking_speed_error_m_s',
             'start_events','eligible_start_events','start_eligibility_rate','start_response_rate',
             'start_success_rate','p95_start_latency_s','p95_stop_latency_s')}),flush=True)
        if name.startswith('motion_'):
            print('MOTION_HOLDOUT_SUMMARY '+name+' '+json.dumps({key:row.get(key) for key in
                ('horizon_success_rate','max_drift_m','worst_motion_length_rmse_m',
                 'worst_motion_roll_rmse_deg','min_motion_amplitude_ratio','max_motion_amplitude_ratio',
                 'min_motion_both_wheels_contact_fraction')}),flush=True)
    (run.parent/'latest-length-run.txt').write_text(str(run)+'\n')
    print('LENGTH_COMPLETE '+str(run), flush=True)
    if args.export_on_complete:
        print('POSTPROCESS exporting verified ONNX; then building deployment archive',flush=True)
        subprocess.run([sys.executable,'-m','wheelleg_rl.export_policy',str(run),
                        '--validation-episodes',str(args.export_validation_episodes)],check=True)
        subprocess.run([sys.executable,'-m','robot_link.make_ground_bundle',
                        '--policy-dir',str(run/'deployment'),'--config',str(run/'deployment/ground_config.json'),
                        '--output',str(run/'upper-pd-drive.zip')],check=True)
        (run/'overnight-complete.json').write_text(json.dumps({'run':str(run),'hardware_tested':False,
            'package':str(run/'upper-pd-drive.zip'),'status':'training_holdout_export_bundle_complete'},indent=2)+'\n')
        print('OVERNIGHT_COMPLETE '+str(run/'upper-pd-drive.zip'),flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
