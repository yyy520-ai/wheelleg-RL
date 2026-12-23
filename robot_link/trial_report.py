"""Summarize the last ground-control launch from bounded JSONL logs, offline."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path

import numpy as np


def log_rows(path):
    """Read rotated logs from oldest to newest, yielding None for malformed rows."""
    path = Path(path)
    if not path.is_file():
        raise FileNotFoundError(path)
    backups = sorted((p for p in path.parent.glob(path.name+'.*') if p.suffix[1:].isdigit()),
                     key=lambda p:int(p.suffix[1:]),reverse=True)
    for file in [*backups,path]:
        with file.open(encoding='utf-8') as stream:
            for line in stream:
                try:
                    row=json.loads(line)
                except ValueError:
                    row=None
                yield row if isinstance(row,dict) else None


def latest_launch(path):
    launch, end, commands, events, errors = None, None, [], [], 0
    for row in log_rows(path):
        if row is None:
            errors += 1
            continue
        kind=row.get('kind')
        if kind=='launch':
            launch,end,commands,events,errors=row,None,[],[],0
        elif kind=='command_sent' and row.get('mode')==2:
            commands.append(row)
        elif kind=='motion_remote_event':
            events.append(row)
        elif kind=='end': end=row
    # Rotated or copied files can overlap; a source command is counted once.
    unique={}
    for row in commands:
        unique[(row.get('session'),row.get('sequence'))]=row
    return launch,end,list(unique.values()),events,errors


def vectors(samples,key,width):
    rows=[]
    for sample in samples:
        value=sample.get(key)
        if value is None: continue
        a=np.asarray(value,dtype=float)
        if a.shape==(width,) and np.isfinite(a).all(): rows.append(a)
    return np.asarray(rows).reshape(-1,width)


def rms(a):
    return float(np.sqrt(np.mean(np.square(a)))) if np.size(a) else None


def summarize(path, *, contact='unknown', measured_drift_cm=None, trial='unspecified'):
    launch,end,commands,events,errors=latest_launch(path)
    samples=[r['control_sample'] for r in commands if isinstance(r.get('control_sample'),dict)]
    rpy=np.rad2deg(vectors(samples,'body_rpy_rad',3))
    odometry=vectors(samples,'odometry_xy_m',2)
    path_error=vectors(samples,'odometry_path_error_body_m',2)
    inferred=[float(r['infer_ms']) for r in commands if isinstance(r.get('infer_ms'),(float,int))
              and math.isfinite(r['infer_ms'])]
    groups={}
    for row in commands: groups.setdefault((row.get('session'),row.get('cycle')),[]).append(row)
    cycles=[]
    for (session,cycle),rows in groups.items():
        stamps=np.asarray([r['host_monotonic_us'] for r in rows],dtype=float)
        intervals=np.diff(stamps)/1000.
        duration=float((stamps[-1]-stamps[0])/1e6)
        cycles.append({'session':session,'cycle':cycle,'commands':len(rows),'sample_span_s':duration,
            'send_rate_hz':(len(rows)-1)/duration if duration>0 else None,
            'p95_send_interval_ms':float(np.percentile(intervals,95)) if len(intervals) else None,
            'max_send_interval_ms':float(intervals.max()) if len(intervals) else None})
    nominal=(launch or {}).get('nominal_leg_length_m')
    track=(launch or {}).get('wheel_track_m')
    modes={}
    command_errors=[]
    for s in samples:
        actual=s.get('estimated_leg_length_m'); target=s.get('requested_leg_length_m')
        if actual is not None and target is not None:
            a,t=np.asarray(actual,float),np.asarray(target,float)
            if a.shape==t.shape==(2,) and np.isfinite([a,t]).all(): command_errors.append(a-t)
    if nominal is not None:
        from robot_interface.leg_motion import tracking_metrics
        for mode in ('heave','sway'):
            actual,desired,roll_error=[],[],[]
            for s in samples:
                p=s.get('leg_motion_program') or {}
                at=s.get('leg_motion_program_elapsed_s',0.)-5.
                if p.get('mode')!=mode or not 0<at<p.get('duration_s',0.) or s.get('leg_motion_cancelled'):
                    continue
                a=s.get('estimated_leg_length_m'); ref=s.get('leg_reference_offset_m')
                if a is None or ref is None: continue
                a,ref=np.asarray(a,float),np.asarray(ref,float)
                if a.shape!=ref.shape or a.shape!=(2,) or not np.isfinite([a,ref]).all(): continue
                actual.append(a-np.asarray(nominal)); desired.append(ref)
                if track and s.get('body_rpy_rad') is not None:
                    roll_error.append(s['body_rpy_rad'][0]-math.atan2(ref[1]-ref[0],track))
            if actual:
                metric=tracking_metrics(actual,desired,[True]*len(actual),
                    roll_error if len(roll_error)==len(actual) else [0.]*len(actual))
                if len(roll_error)!=len(actual): metric['motion_roll_rmse_deg']=None
                modes[mode]=metric
    stop=(end or {}).get('stop_result') or {}
    parser=(end or {}).get('parser') or {}
    warnings=[]
    if launch is None: warnings.append('Launch header missing: retained logs may cover only part of the run')
    if end is None: warnings.append('End record missing: run may be active, truncated or interrupted')
    if not samples: warnings.append('No control samples: use the updated controller to collect motion metrics')
    if errors: warnings.append(f'{errors} malformed JSONL lines skipped')
    if contact=='unknown': warnings.append('Human support/contact was not recorded')
    if measured_drift_cm is None: warnings.append('Physical drift was not measured; encoder odometry is an estimate')
    return {'schema':'wheelleg_trial_report_v1','source_log':str(Path(path).resolve()),'trial':trial,
        'scope':'Controller log statistics; encoder odometry and inverse-IK lengths are estimates',
        'command_execution_verified':False,
        'release':(launch or {}).get('release'),'policy_hashes':(launch or {}).get('policy_hashes'),
        'operator_contact':contact,'measured_max_drift_m':None if measured_drift_cm is None else measured_drift_cm/100.,
        'recording_complete':bool(launch and end and commands and not errors and end.get('fault') is False
            and stop.get('outputs_disabled_observed') is True
            and all(parser.get(k)==0 for k in ('bad_header','bad_crc','partial_timeout'))),
        'exit_reason':(end or {}).get('exit_reason'),'fault':(end or {}).get('fault'),
        'outputs_disabled_observed':stop.get('outputs_disabled_observed'),
        'commands':len(commands),'control_samples':len(samples),'cycles':cycles,
        'pitch_rms_deg':rms(rpy[:,1]) if len(rpy) else None,
        'max_abs_pitch_deg':float(abs(rpy[:,1]).max()) if len(rpy) else None,
        'max_abs_roll_deg':float(abs(rpy[:,0]).max()) if len(rpy) else None,
        'estimated_max_displacement_m':float(np.linalg.norm(odometry-odometry[0],axis=1).max()) if len(odometry) else None,
        'estimated_max_path_error_m':float(np.linalg.norm(path_error,axis=1).max()) if len(path_error) else None,
        'inference_p50_ms':float(np.percentile(inferred,50)) if inferred else None,
        'inference_p95_ms':float(np.percentile(inferred,95)) if inferred else None,
        'estimated_leg_command_rmse_mm':None if not command_errors else rms(command_errors)*1000.,
        'motion_metrics':modes,'motion_events':[r['event'] for r in events],
        'sequence_complete_observed':any(r.get('event')=='sequence_complete' for r in events),
        'warnings':warnings}


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--log',type=Path,default=Path('logs-length/ground.jsonl'))
    p.add_argument('--output',type=Path)
    p.add_argument('--timeline',type=Path,help='Write a standalone HTML timeline of all retained launches')
    p.add_argument('--gap-ms',type=float,default=30.,help='Highlight host RUN gaps at or above this threshold')
    p.add_argument('--trial',choices=('stand','heave','sway','combo','drive','cancel','unspecified'),default='unspecified')
    p.add_argument('--contact',choices=('none','supported','unknown'),default='unknown',help='Operator-reported contact during the run')
    p.add_argument('--measured-drift-cm',type=float,help='Externally measured maximum displacement for a stationary trial')
    args=p.parse_args(argv)
    if not math.isfinite(args.gap_ms) or args.gap_ms<=0:
        p.error('--gap-ms must be finite and positive')
    if args.measured_drift_cm is not None and (not math.isfinite(args.measured_drift_cm) or args.measured_drift_cm<0):
        p.error('--measured-drift-cm must be finite and nonnegative')
    if args.timeline:
        from .trial_timeline import write_timeline
        count = write_timeline(log_rows(args.log),args.timeline,args.gap_ms)
        print(f'已生成 {count} 轮实车时间线 · {args.timeline.resolve()}')
        if args.output is None:
            return
    result=summarize(args.log,contact=args.contact,measured_drift_cm=args.measured_drift_cm,trial=args.trial)
    text=json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n'
    if args.output:
        args.output.parent.mkdir(parents=True,exist_ok=True)
        args.output.write_text(text,encoding='utf-8')
    print(text,end='')


if __name__=='__main__': main()
