"""Turn retained ground-control logs into an offline HTML replay."""
from collections import defaultdict
import json
import math
from pathlib import Path

import numpy as np


def finite(value):
    return isinstance(value,(int,float)) and math.isfinite(value)


def pair(values, scale=1.):
    if isinstance(values,list) and len(values)>=2:
        return [round(v*scale,4) if finite(v) else None for v in values[:2]]
    return [None,None]


def event(time, kind, message, **details):
    return {'t':time,'kind':kind,'message':message,**details}


class Launch:
    def __init__(self, origin, header=None):
        self.origin = origin
        self.header = header or {}
        self.limits = self.header.get('ground_trial_limits') or {}
        self.duration = 0.
        self.commands = []
        self.feedback = []
        self.legs = []
        self.events = []
        self.last_run = {}
        self.sequences = set()
        self.steps = []
        self.overspeed = False
        self.overtilt = False
        self.stop = None
        self.end = None
        self.invalid = 0

    def append(self, row, stamp, gap_ms):
        t = round((stamp-self.origin)/1e6,6)
        self.duration = max(self.duration,t)
        kind = row.get('kind')
        if kind=='start':
            self.limits = row.get('ground_trial_limits') or self.limits
        elif kind=='command_sent' and row.get('mode')==2:
            self.run_sample(row,t,gap_ms)
        elif kind=='full_state':
            self.feedback_sample(row,t)
        elif kind=='stop_begin':
            self.begin_stop(row,t,gap_ms)
        elif kind=='stop_end':
            self.stop = row.get('outputs_disabled_observed')
            label = '确认输出关闭' if self.stop is True else '输出关闭待确认'
            self.events.append(event(t,'confirmed',label,confirmed=self.stop))
        elif kind=='cycle_started':
            self.events.append(event(t,'run',f'进入 RUN · 轮次 {row.get("cycle","—")}'))
        elif kind=='cycle_stopped':
            self.events.append(event(t,'off',f'切回 OFF · 轮次 {row.get("cycle","—")}'))
        elif kind=='motion_remote_event':
            self.events.append(event(t,'motion',str(row.get('event','')),cycle=row.get('cycle')))
        elif kind=='error':
            self.events.append(event(t,'error',str(row.get('reason','程序错误'))))
        elif kind=='end':
            self.end = row
            stop = row.get('stop_result') or {}
            if self.stop is None:
                self.stop = stop.get('outputs_disabled_observed')
            self.events.append(event(t,'end',str(row.get('exit_reason','退出')),fault=row.get('fault')))

    def run_sample(self,row,t,gap_ms):
        session, cycle = row.get('session'),row.get('cycle')
        sequence = row.get('sequence')
        key = session,cycle,sequence
        if sequence is not None and key in self.sequences:
            return
        self.sequences.add(key)
        cycle_key = session,cycle
        previous = self.last_run.get(cycle_key)
        delta = None
        if previous is not None and t > previous:
            delta = round((t-previous)*1000.,3)
            self.steps.append(delta)
            if delta>=gap_ms:
                self.events.append(event(t,'gap',f'RUN 发包间隔 {delta:.2f} ms',
                                         start=previous,gap_ms=delta))
        self.last_run[cycle_key] = t
        infer = row.get('infer_ms')
        self.commands.append([t,delta,round(infer,3) if finite(infer) else None])
        sample = row.get('control_sample') or {}
        desired = pair(sample.get('requested_leg_length_m'),1000.)
        measured = pair(sample.get('estimated_leg_length_m'),1000.)
        if any(v is not None for v in desired+measured):
            self.legs.append([t,*desired,*measured])

    def feedback_sample(self,row,t):
        full = row.get('full')
        if row.get('processing_status')!='accepted' or not isinstance(full,dict):
            return
        wheel = pair(full.get('wheel_velocity_rad_s'))
        tilt = pair(full.get('rpy_rad'),180./math.pi)
        self.feedback.append([t,*wheel,*tilt])
        active = bool(full.get('flags',0)&12) or bool(row.get('run_abort_reason'))
        wheel_limit = self.limits.get('wheel_speed_stop_rad_s')
        tilt_limit = self.limits.get('running_tilt_deg')
        right,left = (abs(v) if v is not None else 0. for v in wheel)
        roll,pitch = (abs(v) if v is not None else 0. for v in tilt)
        overspeed = active and finite(wheel_limit) and max(right,left)>=wheel_limit
        overtilt = active and finite(tilt_limit) and max(roll,pitch)>=tilt_limit
        if overspeed and not self.overspeed:
            side = '右轮' if right>=left else '左轮'
            self.events.append(event(t,'overspeed',f'{side}轮速越界 · {max(right,left):.2f} rad/s',
                                     limit=wheel_limit))
        if overtilt and not self.overtilt:
            axis = '横滚' if roll>=pitch else '俯仰'
            self.events.append(event(t,'tilt',f'{axis}越界 · {max(roll,pitch):.2f}°',
                                     limit=tilt_limit))
        self.overspeed,self.overtilt = overspeed,overtilt

    def begin_stop(self,row,t,gap_ms):
        cycle = row.get('cycle')
        previous = max((stamp for (_,c),stamp in self.last_run.items() if c==cycle),default=None)
        if previous is not None and (delta := round((t-previous)*1000.,3))>=gap_ms:
            self.events.append(event(t,'stop_gap',f'末条 RUN 到停机请求 {delta:.2f} ms',
                                     start=previous,gap_ms=delta))
        self.events.append(event(t,'stop',str(row.get('reason','停机请求'))))
        self.stop = None
        self.last_run.clear()

    def record(self):
        end = self.end or {}
        return dict(utc=self.header.get('utc'),release=self.header.get('release'),
                    duration=self.duration,has_header=bool(self.header),has_end=self.end is not None,
                    fault=end.get('fault'),exit=end.get('exit_reason'),disabled=self.stop,
                    invalid=self.invalid,limits=self.limits,
                    interval_p99_ms=round(float(np.percentile(self.steps,99)),3) if self.steps else None,
                    interval_max_ms=max(self.steps,default=None),commands=self.commands,
                    feedback=self.feedback,legs=self.legs,events=sorted(self.events,key=lambda item:item['t']))


def collect_timeline(rows,gap_ms):
    launches = []
    current = None
    for row in rows:
        stamp = row.get('host_monotonic_us') if row is not None else None
        if not finite(stamp):
            if current is not None:
                current.invalid += 1
            continue
        if row.get('kind')=='launch' or current is None:
            # The oldest rotation can start halfway through a launch.
            current = Launch(stamp,row if row.get('kind')=='launch' else None)
            launches.append(current)
        current.append(row,stamp,gap_ms)
    return [launch.record() for launch in launches]


def write_timeline(rows,output,gap_ms):
    launches = collect_timeline(rows,gap_ms)
    if not launches:
        raise ValueError('日志中没有可回放的主机时间戳')
    data = json.dumps({'gap_ms':gap_ms,'launches':launches},ensure_ascii=False,
                      separators=(',',':'),allow_nan=False)
    # Escape markup delimiters before embedding log data in an HTML script node.
    data = data.replace('<',r'\u003c').replace('>',r'\u003e').replace('&',r'\u0026')
    template = Path(__file__).with_suffix('.html').read_text(encoding='utf-8')
    path = Path(output)
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(template.replace('<!--TIMELINE_DATA-->',data,1),encoding='utf-8')
    return len(launches)
