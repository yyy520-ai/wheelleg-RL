"""MC02 v2 monitor, shadow, TEST_ONLY and gated profile-5 RUN client."""
import argparse
import json
from pathlib import Path
import socket
import struct
import time

from .protocol_v2 import (Frame,Parser,HELLO,HELLO_ACK,JOINT_STATE,CONTROL_STATUS,EVENT_ACK,
                          Q_REF,hello,check_hello,decode_joint,decode_status,newer)
from .transport import Channel,precise_waits


class Monitor:
    def __init__(self,signs=(1,1,1,1),diagnostic=False):
        self.signs=signs
        self.diagnostic=diagnostic
        self.session=None;self.last_sequence=None;self.tx_sequence=0
        self.status=None;self.joint=None;self.status_at=None;self.joint_at=None
        self.last_event=None
        self.counts={'status':0,'joint':0,'acks':0,'rejected':0,'invalid':0,'cache_clears':0}

    def reset(self,session):
        self.session=session;self.last_sequence=None;self.tx_sequence=0
        self.status=None;self.joint=None;self.status_at=None;self.joint_at=None;self.last_event=None
        self.counts['cache_clears']+=1

    def reply(self,kind,payload):
        frame=Frame(kind,self.session,self.tx_sequence,time.monotonic_ns()//1000,payload)
        self.tx_sequence=(self.tx_sequence+1)&0xffffffff
        return frame

    def receive(self,frame,at=None):
        at=time.monotonic() if at is None else at
        try:
            if frame.kind==HELLO:
                check_hello(frame.payload,1)
                if self.session==frame.session and not newer(frame.sequence,self.last_sequence):
                    self.counts['rejected']+=1;return []
                self.reset(frame.session);self.last_sequence=frame.sequence
                return [self.reply(HELLO_ACK,hello(2))]
            if frame.kind not in (JOINT_STATE,CONTROL_STATUS):
                self.counts['rejected']+=1;return []
            # Parse before binding a diagnostic session to an unauthenticated stream.
            value=decode_joint(frame.payload) if frame.kind==JOINT_STATE else decode_status(frame.payload)
            if self.session is None and self.diagnostic:self.reset(frame.session)
            if frame.session!=self.session or not newer(frame.sequence,self.last_sequence):
                self.counts['rejected']+=1;return []
            self.last_sequence=frame.sequence
            if frame.kind==CONTROL_STATUS:
                if self.status:
                    for field in ('mode_epoch','zero_epoch','event_id'):
                        if value[field]!=self.status[field] and not newer(value[field],self.status[field]):
                            self.counts['rejected']+=1;return []
                changed=self.status is None or any(value[k]!=self.status[k] for k in ('mode_epoch','zero_epoch'))
                new_event=value['event_id']!=self.last_event
                # Event bits are coalesced. Clear caches on transition, use current status.
                if changed or (new_event and value['pending_events'] & ((1<<0)|(1<<1)|(1<<2)|(1<<3)|(1<<5)|(1<<6)|(1<<7)|(1<<8))):
                    self.joint=None;self.joint_at=None;self.counts['cache_clears']+=1
                self.status=value;self.status_at=at;self.last_event=value['event_id']
                self.counts['status']+=1
                if value['pending_events']:
                    self.counts['acks']+=1
                    return [self.reply(EVENT_ACK,struct.pack('<I',value['event_id']))]
            else:
                if self.status is None or value['zero_epoch']!=self.status['zero_epoch']:
                    self.counts['rejected']+=1;return []
                self.joint=value;self.joint_at=at;self.counts['joint']+=1
        except (ValueError,struct.error):
            self.joint=None;self.joint_at=None;self.status=None;self.status_at=None
            self.counts['invalid']+=1
        return []

    def snapshot(self,at=None):
        at=time.monotonic() if at is None else at
        s,j=self.status,self.joint
        reasons=[]
        if s is None or at-self.status_at>.5:reasons.append('status_missing_or_stale')
        if j is None or at-self.joint_at>.05:reasons.append('joint_missing_or_stale')
        ages=None
        if j:
            ages=[a+max(0,at-self.joint_at)*1000 for a in j['sample_age_ms']]
            if max(ages)>50:reasons.append('joint_age_exceeds_50ms')
            if (j['tracking_mask'],j['reference_mask'],j['fault_mask'],j['zero_wait_mask'])!=(15,15,0,0) or any(j['angle_fault']):
                reasons.append('joint_reference_invalid')
        if s:
            if not s['rc_online'] or s['mode']!=2 or not s['rl_requested']:reasons.append('rl_not_requested')
            # Since local hip PD was added, this bit means ANY actuator is on.
            # It is not a wheel-RUN acknowledgement or a monitor protocol fault.
            if (s['tracking_mask'],s['reference_mask'],s['fault_mask'],s['zero_wait_mask'])!=(15,15,0,0):
                reasons.append('status_reference_invalid')
            if s['zero_state'] in (1,2,3,5,6):reasons.append('zero_in_progress_or_failed')
        if self.signs is None:reasons.append('model_signs_not_calibrated')
        q=None
        if j and not reasons:
            q=[r+sign*p for r,sign,p in zip(Q_REF,self.signs,j['output_position_rad'])]
        return {'session':self.session,'status':s,'joint':j,'q_model_rad':q,
                'joint_coordinate_convention':'dm_cw_m3508_ccw_v2',
                'sample_age_lower_bound_ms':ages,'transport_delay_known':False,
                'diagnostic_gates':reasons,'policy_ready':False,'motor_commands_sent':False,
                'missing_observations':['imu_body_attitude_and_gyro','hip_velocities','wheel_velocities','previous_accepted_torques'],
                'counts':dict(self.counts)}


def serve(channel,args):
    if args.profile!=2:
        from .full_v2 import serve_full
        return serve_full(channel,args)
    monitor=Monitor(args.model_signs,args.diagnostic_no_handshake)
    parser=Parser();start=time.monotonic();next_print=start
    args.log.parent.mkdir(parents=True,exist_ok=True)
    with args.log.open('a',encoding='utf-8') as log,precise_waits():
        def record(kind,value):
            log.write(json.dumps({'host_monotonic_us':time.monotonic_ns()//1000,'kind':kind,**value},ensure_ascii=False)+'\n')
            log.flush()
        record('start',{'mode':'ACK_ONLY','diagnostic_no_handshake':args.diagnostic_no_handshake})
        try:
            while not args.seconds or time.monotonic()-start<args.seconds:
                for frame in parser.feed(channel.receive(.002)):
                    before=monitor.counts['status']
                    for reply in monitor.receive(frame):channel.send(reply.encode())
                    if monitor.counts['status']!=before:
                        record('status',{'session':monitor.session,'status':monitor.status})
                now=time.monotonic()
                if now>=next_print:
                    snap=monitor.snapshot(now);record('snapshot',snap)
                    print(json.dumps(snap,ensure_ascii=False),flush=True);next_print=now+.5
                time.sleep(.001)
        except (EOFError,OSError,KeyboardInterrupt) as exc:
            record('disconnect',{'reason':str(exc)})
        finally:
            channel.close()
            record('end',{'counts':monitor.counts,'parser':parser.stats,'motor_commands_sent':False})


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--serial',help='Explicit Pi UART/USB device; no automatic port selection')
    p.add_argument('--baud',type=int,default=460800)
    p.add_argument('--profile',type=int,choices=(2,3,4,5,7,8,9),default=5,
                   help='2 angles; 3 full 50 Hz; 4 proposed split deadlines; 5 wheels 100 Hz; 7 hip targets; 8 six motor torques 100 Hz')
    p.add_argument('--mode',choices=('monitor','shadow','test','stop','run','wheel-probe','friction-test'),default='monitor',
                   help='run uses policy; wheel-probe is a bounded current diagnostic; friction-test is the '
                        'airborne breakaway/speed-hold sequence; all exit with STOP')
    p.add_argument('--probe-wheel',choices=('right','left','both'),
                   help='wheel-probe/friction-test: selected wheel(s), default both')
    p.add_argument('--probe-peak-nm',type=float,
                   help='wheel-probe: peak in (0, 0.8] Nm, default 0.4; friction-test: ramp ceiling, default 0.8')
    p.add_argument('--friction-direction',choices=('pos','neg','both'),default='both')
    p.add_argument('--friction-phase',choices=('all','breakaway','speed'),default='all')
    p.add_argument('--friction-trials',type=int,default=8,help='breakaway trials per direction, spread over one revolution')
    p.add_argument('--friction-ramp',type=float,default=.2,help='breakaway ramp, Nm/s')
    p.add_argument('--friction-speeds',type=float,nargs='+',default=[.5,1.,2.,4.,8.],help='speed-hold targets, rad/s')
    p.add_argument('--friction-hold',type=float,default=3.,help='seconds per speed hold')
    p.add_argument('--policy-dir',type=Path,help='Matched policy bundle; required for shadow/run, optional for test')
    p.add_argument('--host',default='127.0.0.1')
    p.add_argument('--port',type=int,default=8766)
    p.add_argument('--seconds',type=float,default=0)
    p.add_argument('--once',action='store_true')
    p.add_argument('--diagnostic-no-handshake',action='store_true',help='For firmware packer bring-up: bind first valid v2 session; ACK only')
    p.add_argument('--model-signs',nargs=4,type=int,choices=(-1,1),default=[1,1,1,1],help='CW model signs, default +1 for all four output-CW encoder channels')
    p.add_argument('--log',type=Path,default=Path('logs/upper-v2.jsonl'))
    p.add_argument('--log-full-state',action='store_true',
                   help='monitor: log every FULL_STATE; wheel-probe always enables this')
    args=p.parse_args()
    if args.mode not in ('wheel-probe','friction-test') and (args.probe_wheel is not None or args.probe_peak_nm is not None):
        p.error('--probe-wheel/--probe-peak-nm are only accepted in wheel-probe/friction-test mode')
    if args.seconds<0 or not 1<=args.port<=65535 or args.baud<=0:p.error('Invalid timing/port/baud')
    if args.profile==2 and (args.mode!='monitor' or args.policy_dir):p.error('Profile 2 is angle monitoring only')
    if args.log_full_state and (args.mode not in ('monitor','wheel-probe','friction-test') or args.profile==2):
        p.error('--log-full-state requires monitor/wheel-probe/friction-test mode and a full-state profile')
    if args.profile!=2 and args.diagnostic_no_handshake:p.error('Full-state profiles require handshake')
    if args.mode in ('shadow','run') and not args.policy_dir:p.error('shadow/run requires --policy-dir')
    if args.mode=='run' and (args.profile not in (5,7,8,9) or args.baud!=460800):
        p.error('RUN requires --profile 5/7/8/9 --baud 460800')
    if args.mode=='wheel-probe':
        from .wheel_probe import WheelProbe, service_seconds
        if args.profile!=5 or args.baud!=460800 or args.policy_dir:
            p.error('wheel-probe requires --profile 5 --baud 460800 and no --policy-dir')
        try:
            args.seconds=service_seconds(args.seconds)
            probe=WheelProbe('both' if args.probe_wheel is None else args.probe_wheel,
                             .4 if args.probe_peak_nm is None else args.probe_peak_nm)
            args.probe_wheel=probe.wheel;args.probe_peak_nm=probe.peak_nm
        except ValueError as exc:p.error(str(exc))
    if args.mode=='friction-test':
        from .friction_probe import FrictionTest
        if args.profile!=5 or args.baud!=460800 or args.policy_dir:
            p.error('friction-test requires --profile 5 --baud 460800 and no --policy-dir')
        try:
            args.friction=FrictionTest('both' if args.probe_wheel is None else args.probe_wheel,
                args.friction_direction,args.friction_phase,args.friction_trials,args.friction_ramp,
                .8 if args.probe_peak_nm is None else args.probe_peak_nm,
                tuple(args.friction_speeds),args.friction_hold)
        except ValueError as exc:p.error(str(exc))
        # Whole sequence plus margin for handshake/leg settling; Ctrl+C or double-down still stops.
        args.seconds=args.seconds or args.friction.max_seconds()+20
        print('FRICTION_TEST '+json.dumps(args.friction.snapshot(0),ensure_ascii=False),flush=True)
    if args.profile in (5,7,8,9) and args.baud<230400:p.error('100 Hz requires at least 230400 baud')
    if args.serial:
        channel=Channel.uart(args.serial,args.baud)
        try:serve(channel,args)
        finally:channel.close()
        return
    with socket.socket() as listener:
        listener.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
        listener.bind((args.host,args.port));listener.listen(1)
        print('LISTENING '+json.dumps({'host':args.host,'port':args.port,'mode':args.mode,'profile':args.profile}),flush=True)
        try:
            while True:
                sock,_=listener.accept()
                channel=Channel(sock=sock)
                try:serve(channel,args)
                finally:channel.close()
                if args.once or args.mode in ('run','wheel-probe','friction-test'):break
        except KeyboardInterrupt:pass


if __name__=='__main__':main()
