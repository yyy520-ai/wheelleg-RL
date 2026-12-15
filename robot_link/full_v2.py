"""Full observations, TEST_ONLY and gated profile-5 wheel RUN commands.

Profile 3 matches current firmware (source TTL <=30 ms). Profile 4 is an
explicit opt-in proposal: admission age <30 ms, expiry source+60 ms.
Profile 5 is the faster 100 Hz contract, retaining source TTL <=30 ms.
The MCU's clock is authoritative. Host age calculations are lower bounds.
"""
import json
import math
import struct
import time
from dataclasses import replace

from .protocol_v2 import (Parser,Frame,HELLO,HELLO_ACK,CONTROL_STATUS,
                          JOINT_STATE,hello,newer)
from .upper_v2 import Monitor
from .transport import precise_waits
from .wheel_probe import WheelProbe, service_seconds, STOP_RESERVE_SECONDS

FULL_STATE, COMMAND = 0x14, 0x20
LEGS_STATE, LEGS_COMMAND = 0x15, 0x22
TORQUE_STATE, TORQUE_COMMAND = 0x16, 0x23
LENGTH_STATE = 0x17
RC_FEEDBACK = struct.Struct("<5hHI")
FULL = struct.Struct('<IIIH10B10H28f')
COMMAND_PAYLOAD = struct.Struct('<IQHBB2fII')
LEGS_FEEDBACK = struct.Struct('<IHBB8f')
LEGS_COMMAND_PAYLOAD = struct.Struct('<IQHBB2fII4f')
PROFILES = {3: {'hz':50,'admission_ms':30,'ttl_ms':30},
            4: {'hz':50,'admission_ms':30,'ttl_ms':60},
            5: {'hz':100,'admission_ms':30,'ttl_ms':30},
            7: {'hz':100,'admission_ms':30,'ttl_ms':30},
            8: {'hz':100,'admission_ms':30,'ttl_ms':30},
            9: {'hz':100,'admission_ms':30,'ttl_ms':30}}


def wire_ms(size, baud):
    return size*10_000/baud


def timing_budget(baud=115200,profile=3):
    contract=PROFILES[profile]
    state_size,command_size=(222,74) if profile in (7,8,9) else (182,58)
    if profile == 9: state_size = 238
    forward,back=wire_ms(state_size,baud),wire_ms(command_size,baud)
    period=1000/contract['hz']
    return {**contract,'baud':baud,'bytes_per_second_per_direction':baud/10,
            'full_state_wire_ms':forward,'command_wire_ms':back,
            'round_trip_wire_only_ms':forward+back,
            'normal_mcu_tx_utilization':(state_size*contract['hz']+58*10)/(baud/10),
            'nominal_coverage_required_without_processing_ms':period+forward+back,
            'nominal_uncovered_gap_wire_only_ms':max(0,period+forward+back-contract['ttl_ms']),
            'host_clock_synchronized':False}


def decode_full(payload):
    if len(payload)!=FULL.size:raise ValueError('FULL_STATE length')
    v=FULL.unpack(payload)
    names=('mode_epoch','zero_epoch','feedback_sequence','flags',
           'hip_position_valid_mask','hip_velocity_valid_mask','hip_model_valid_mask',
           'wheel_valid_mask','wheel_model_valid_mask','previous_torque_valid_mask',
           'dm_fault_mask','joint_fault_mask','reference_mask','zero_wait_mask')
    s=dict(zip(names,v[:14]))
    if s['flags']&~63:raise ValueError('FULL_STATE reserved flags')
    for name in names[4:]:
        limit=3 if name in ('wheel_valid_mask','wheel_model_valid_mask','previous_torque_valid_mask') else 15
        if s[name]>limit:raise ValueError('FULL_STATE mask')
    if not all(math.isfinite(x) for x in v[24:]):raise ValueError('FULL_STATE nonfinite')
    s.update(imu_age_ms=v[14],hip_age_ms=list(v[15:19]),wheel_age_ms=list(v[19:21]),
             wheel_command_age_ms=list(v[21:23]),snapshot_age_ms=v[23],
             quaternion_wxyz=list(v[24:28]),rpy_rad=list(v[28:31]),
             gyro_body_rad_s=list(v[31:34]),accel_body_m_s2=list(v[34:37]),
             gravity_body=list(v[37:40]),hip_position_rad=list(v[40:44]),
             hip_velocity_rad_s=list(v[44:48]),wheel_velocity_rad_s=list(v[48:50]),
             previous_wheel_torque_nm=list(v[50:52]))
    return s


def policy_state(s,frame):
    return {'schema':'mc02_state_v1','joint_coordinate_convention':'dm_cw_m3508_ccw_v2',
            'sequence':frame.sequence,'sample_time_us':frame.timestamp_us,
            'imu_valid':bool(s['flags']&1),'fault_flags':s['dm_fault_mask']|s['joint_fault_mask'],
            **{n:s[n] for n in ('quaternion_wxyz','gyro_body_rad_s','hip_position_rad',
               'hip_velocity_rad_s','wheel_velocity_rad_s','previous_wheel_torque_nm')}}


def decode_legs(payload):
    if len(payload)!=FULL.size+LEGS_FEEDBACK.size:raise ValueError('LEGS_STATE length')
    state=decode_full(payload[:FULL.size])
    seq,age,phase,flags,*values=LEGS_FEEDBACK.unpack(payload[FULL.size:])
    if flags&12 or phase>6 or not all(math.isfinite(x) for x in values):
        raise ValueError('LEGS_STATE control feedback')
    state.update(hip_command_sequence=seq,hip_control_age_ms=age,hip_control_state=phase,
                 hip_stance_ready=bool(flags&1),hip_rl_active=bool(flags&2),
                 hip_saturated_mask=flags>>4,hip_requested_rad=values[:4],hip_target_rad=values[4:])
    return state


def decode_length(payload):
    if len(payload) != FULL.size+LEGS_FEEDBACK.size+RC_FEEDBACK.size:
        raise ValueError('LENGTH_STATE length')
    state = decode_legs(payload[:-RC_FEEDBACK.size])
    *channels, age, sequence = RC_FEEDBACK.unpack(payload[-RC_FEEDBACK.size:])
    if any(abs(c)>660 for c in channels):
        raise ValueError('LENGTH_STATE invalid RC channels')
    state.update(rc_channels=channels, rc_age_ms=age, rc_sequence=sequence)
    return state


def decode_torque(payload):
    if len(payload)!=FULL.size+LEGS_FEEDBACK.size:raise ValueError('TORQUE_STATE length')
    state=decode_full(payload[:FULL.size])
    seq,age,phase,flags,*values=LEGS_FEEDBACK.unpack(payload[FULL.size:])
    if flags&8 or phase>6 or not all(math.isfinite(x) for x in values):
        raise ValueError('TORQUE_STATE control feedback')
    if bool(flags&4) and not flags&2:raise ValueError('Torque active without RL')
    state.update(hip_command_sequence=seq,hip_control_age_ms=age,hip_control_state=phase,
                 hip_stance_ready=bool(flags&1),hip_rl_active=bool(flags&2),
                 hip_torque_active=bool(flags&4),hip_saturated_mask=flags>>4,
                 hip_requested_torque_nm=values[:4],hip_submitted_torque_nm=values[4:])
    return state


class FullMonitor(Monitor):
    def __init__(self,profile=3,baud=115200,mode='monitor',runtime=None,*,probe_wheel=None,probe_peak_nm=None,friction=None):
        self.command_payload=LEGS_COMMAND_PAYLOAD if profile in (7,8,9) else COMMAND_PAYLOAD
        self.command_kind=TORQUE_COMMAND if profile==8 else LEGS_COMMAND if profile in (7,9) else COMMAND
        self.state_kind=LENGTH_STATE if profile==9 else TORQUE_STATE if profile==8 else LEGS_STATE if profile==7 else FULL_STATE
        self.state_size=238 if profile==9 else 222 if profile in (7,8,9) else 182
        if profile not in PROFILES or mode not in ('monitor','shadow','test','stop','run','wheel-probe','friction-test'):
            raise ValueError('Full-state mode/profile')
        if baud<=0 or (profile in (5,7,8,9) and timing_budget(baud,profile)['normal_mcu_tx_utilization']>.9):
            raise ValueError('100 Hz full-state requires at least 230400 baud')
        if mode=='run':
            from robot_interface.observation import GYRO_SCHEMAS, LEGS_SCHEMA, TORQUE_SCHEMA, LENGTH_SCHEMA, validate_gyro_preprocessing
            if profile not in (5,7,8,9) or baud!=460800 or runtime is None:
                raise ValueError('RUN requires profile 5/7/8, 460800 baud and a trained policy')
            expected_profile = {LEGS_SCHEMA:7, TORQUE_SCHEMA:8, LENGTH_SCHEMA:9}.get(runtime.spec['observation_schema'], 5)
            if expected_profile != profile:
                raise ValueError('V5/profile7, V6/profile8, length-history/profile9, wheels/profile5 required')
            if profile in (7,8,9):
                from robot_interface.policy_runtime import validate_legs_hardware
                validate_legs_hardware(runtime.spec)
            if (runtime.is_demo or runtime.spec['observation_schema'] not in GYRO_SCHEMAS
                or runtime.spec.get('proposed_policy_rate_hz')!=100
                or not math.isclose(runtime.spec['wheel_torque_scale_nm'],2.8,abs_tol=1e-6)):
                raise ValueError('RUN policy must match body-gyro-v3/v4 / 100 Hz / 2.8 Nm')
            validate_gyro_preprocessing(runtime.spec)
        if mode in ('wheel-probe','friction-test') and (profile!=5 or baud!=460800 or runtime is not None):
            raise ValueError(mode+' requires profile 5, 460800 baud and no policy')
        if (mode=='friction-test')!=(friction is not None):
            raise ValueError('friction-test requires a FrictionTest and nothing else accepts one')
        if mode!='wheel-probe' and (probe_wheel is not None or probe_peak_nm is not None):
            raise ValueError('probe options are only accepted in wheel-probe mode')
        self.profile,self.baud,self.mode,self.runtime=profile,baud,mode,runtime
        self.probe=(WheelProbe('both' if probe_wheel is None else probe_wheel,
                               .4 if probe_peak_nm is None else probe_peak_nm)
                    if mode=='wheel-probe' else friction)
        self.last_probe_command=None
        self.full=self.full_frame=self.full_at=None
        self.consumed=None;self.stop_sent=False;self.confirmed=False
        self.last_inference=None;self.last_gate=[]
        self.run_started=False;self.run_abort_reason=None;self.wheel_output_seen=False
        self.stopping=False
        self.last_run_at=None;self.first_run_at=None
        from robot_interface.observation import HeadingTracker, ObservationHistory
        self.history=ObservationHistory(runtime.spec if runtime else {})
        self.heading=HeadingTracker(runtime.spec if runtime is not None else None)
        self.leg_motion_program = {'mode':'off'}
        self.motion_remote = None
        super().__init__()
        self.counts.update(full=0,command_test=0,command_stop=0,command_run=0,
                           run_write_attempts=0,inferences=0,superseded=0)

    def stop_payload(self):
        return self.command_payload.pack(0,0,0,0,0,0.,0.,0,0,*([0.]*4 if self.profile in (7,8,9) else []))

    def decode_state(self,payload):
        return decode_length(payload) if self.profile==9 else decode_torque(payload) if self.profile==8 else decode_legs(payload) if self.profile==7 else decode_full(payload)

    @property
    def actuating(self):
        return self.mode in ('run','wheel-probe','friction-test')

    @property
    def command_source(self):
        return 'wheel_probe' if self.probe is not None else ('policy' if self.runtime is not None else self.mode)

    def clear_full(self,reason='state_or_epoch_invalidated'):
        if self.actuating and self.run_started and not self.stopping and self.run_abort_reason is None:
            self.run_abort_reason=reason
        self.full=self.full_frame=self.full_at=None;self.last_inference=None
        self.history.reset()
        self.heading.reset()

    def reset(self,session):
        super().reset(session)
        self.clear_full();self.consumed=None;self.stop_sent=False;self.confirmed=False

    def receive(self,frame,at=None):
        at=time.perf_counter() if at is None else at
        if frame.kind!=self.state_kind:
            if frame.kind in (JOINT_STATE,FULL_STATE,LEGS_STATE,TORQUE_STATE,LENGTH_STATE):
                self.clear_full();self.counts['rejected']+=1;return []
            before=(self.counts['cache_clears'],self.counts['invalid'])
            replies=super().receive(frame,at)
            if before!=(self.counts['cache_clears'],self.counts['invalid']):self.clear_full()
            if frame.kind==HELLO:
                replies=[replace(r,payload=hello(2,self.profile)) if r.kind==HELLO_ACK else r for r in replies]
            return replies
        try:
            s=self.decode_state(frame.payload)
            if frame.session!=self.session or not newer(frame.sequence,self.last_sequence):
                self.counts['rejected']+=1;return []
            self.last_sequence=frame.sequence
            if self.status is None or any(s[k]!=self.status[k] for k in ('mode_epoch','zero_epoch')):
                self.clear_full();self.counts['rejected']+=1;return []
            if self.full_frame and frame.timestamp_us<=self.full_frame.timestamp_us:
                self.clear_full();self.counts['rejected']+=1;return []
            if self.full_frame and self.consumed!=self.full_frame.sequence:self.counts['superseded']+=1
            self.full,self.full_frame,self.full_at=s,frame,at
            self.confirmed=True;self.counts['full']+=1
            self.wheel_output_seen |= bool(s['flags']&8)
            # Latch from every accepted valid frame, including one superseded
            # later in the same read; record_full still saves the trigger frame.
            if (self.probe is not None and not self.stopping
                    and self.probe.speed_limit_reached(s['wheel_velocity_rad_s'],
                        s['wheel_valid_mask'] & s['wheel_model_valid_mask'])
                    and self.run_abort_reason is None):
                self.run_abort_reason='wheel_probe_speed_limit'
            # A later good frame in this read must not erase an observed loss
            # of a running actuator's gate (for example hip output disabled).
            if self.actuating and self.run_started and not self.stopping and self.run_abort_reason is None:
                reasons,_=self.gates(at)
                if reasons:self.last_gate=reasons;self.run_abort_reason=';'.join(reasons)
        except (ValueError,struct.error):
            self.clear_full();self.counts['invalid']+=1
        return []

    def gates(self,at,queued_ms=0):
        s=self.full;status=self.status;reasons=[]
        if not self.confirmed or s is None:return ['full_state_missing'],None
        if status is None or at-self.status_at>.5:reasons.append('status_stale')
        elif (status['mode'],status['rc_online'],status['rl_requested'])!=(2,1,1):
            reasons.append('rl_not_requested')
        elif (status['tracking_mask'],status['reference_mask'],status['fault_mask'],status['zero_wait_mask'])!=(15,15,0,0):
            reasons.append('status_reference_invalid')
        elif status['zero_state'] in (1,2,3,5,6):reasons.append('zero_in_progress_or_failed')
        if s['flags']&0x33!=0x33:reasons.append('full_or_imu_or_remote_invalid')
        if self.profile==9 and (s['rc_age_ms']>100 or not s['rc_sequence']):
            reasons.append('remote_command_stale')
        if self.actuating and not s['flags']&4:reasons.append('hip_output_not_enabled')
        if self.profile in (7,8,9) and s['flags']&4:
            if not s['hip_stance_ready']:reasons.append('hip_stance_not_ready')
            if s['hip_control_state']!=5:reasons.append('hip_control_not_running')
            if self.profile in (7,9):
                if any(abs(x)>.500001 for x in s['hip_requested_rad']):reasons.append('hip_request_out_of_range')
            else:
                if max(map(abs,s['hip_requested_torque_nm']+s['hip_submitted_torque_nm']))>3.500001:
                    reasons.append('hip_torque_out_of_range')
                if max(map(abs,s['hip_position_rad']))>.5 or max(map(abs,s['hip_velocity_rad_s']))>10:
                    reasons.append('hip_motion_limit')
        for name,value in (('hip_position_valid_mask',15),('hip_velocity_valid_mask',15),
                ('hip_model_valid_mask',15),('wheel_valid_mask',3),('wheel_model_valid_mask',3),
                ('previous_torque_valid_mask',3),('reference_mask',15),
                ('dm_fault_mask',0),('joint_fault_mask',0),('zero_wait_mask',0)):
            if s[name]!=value:reasons.append(name)
        if s['snapshot_age_ms']>20 or s['imu_age_ms']>20 or max(s['hip_age_ms']+s['wheel_age_ms'])>50:
            reasons.append('invalid_source_ages')
        if not .8<math.sqrt(sum(x*x for x in s['quaternion_wxyz']))<1.2:reasons.append('invalid_quaternion')
        if any(abs(t)>2.8+1e-5 for t in s['previous_wheel_torque_nm']):reasons.append('invalid_previous_torque')
        waited=max(0,at-self.full_at)*1000
        if (self.profile in (7,8,9) and s['flags']&4 and
                s['hip_control_age_ms']+wire_ms(self.state_size,self.baud)+waited>20):
            reasons.append('hip_control_stale')
        age=s['snapshot_age_ms']+wire_ms(self.state_size,self.baud)+waited
        arrival=age+queued_ms+wire_ms(self.command_payload.size+26,self.baud)
        if arrival>=PROFILES[self.profile]['admission_ms']:reasons.append('known_late_reference')
        return reasons,{'source_age_at_receive_lower_bound_ms':s['snapshot_age_ms']+wire_ms(self.state_size,self.baud),
                        'estimated_source_age_at_command_arrival_lower_bound_ms':arrival,
                        'imu_age_now_lower_bound_ms':s['imu_age_ms']+wire_ms(self.state_size,self.baud)+waited,
                        'unknown_usb_and_queue_delay':True}

    def prepare(self,at=None,queued_ms=0):
        at=time.perf_counter() if at is None else at
        if self.actuating:
            if self.run_abort_reason is not None:return None
            if self.probe is not None and self.probe.complete:return None
            if self.run_started:
                reasons,_=self.gates(at,queued_ms)
                if reasons:
                    self.last_gate=reasons;self.run_abort_reason=';'.join(reasons);return None
        if self.mode=='stop':
            if self.session is not None and self.status is not None and not self.stop_sent:
                self.stop_sent=True
                return self.stop_payload()
            return None
        if self.mode=='monitor' or self.full_frame is None or self.consumed==self.full_frame.sequence:return None
        self.consumed=self.full_frame.sequence
        self.last_gate,budget=self.gates(at,queued_ms)
        if self.last_gate:return None
        started=time.perf_counter();torque=[0.,0.];hips=[0.]*4
        if self.probe is not None:
            torque=self.probe.torque(at,self.full)
        elif self.runtime is not None:
            from robot_interface.observation import build_observation
            if not self.run_started:
                self.heading.reset()
                self.history.reset()
                if self.motion_remote is not None:
                    self.motion_remote.reset()
            try:
                state=policy_state(self.full,self.full_frame)
                if self.profile in (7,9):
                    state['previous_hip_target_offset_rad']=[q-z for q,z in zip(
                        self.full['hip_requested_rad'],self.runtime.spec['hip_zero_rad'])]
                if self.profile==8:
                    state['previous_hip_torque_nm']=self.full['hip_submitted_torque_nm']
                if self.profile==9:
                    from robot_interface.observation import remote_velocity, remote_yaw_rate
                    if self.full['rc_age_ms'] > 100 or not self.full['rc_sequence']:
                        raise ValueError('Stale remote command')
                    state['command_velocity_m_s'] = remote_velocity(self.full['rc_channels'], self.runtime.spec)
                    state['command_yaw_rate_rad_s'] = remote_yaw_rate(self.full['rc_channels'], self.runtime.spec)
                    if self.runtime.spec.get('leg_motion'):
                        state['leg_motion_program'] = self.leg_motion_program
                        state['leg_motion_cancel'] = bool(state['command_velocity_m_s'] or state['command_yaw_rate_rad_s'])
                        if self.motion_remote is not None:
                            drive_active=bool(state['leg_motion_cancel'] or
                                abs(self.heading.command_velocity)>1e-6 or abs(self.heading.command_yaw_rate)>1e-6)
                            selection=self.motion_remote.update(self.full_frame.timestamp_us,
                                self.full['rc_channels'],drive_active=drive_active,
                                can_start=max(map(abs,self.full['wheel_velocity_rad_s']))<=1. and
                                          max(map(abs,self.full['rpy_rad'][:2]))<=math.radians(5.))
                            state.update(leg_motion_program=selection['program'],
                                leg_motion_restart=selection['restart'],
                                leg_motion_cancel=bool(selection['cancel'] or state['leg_motion_cancel']),
                                leg_motion_remote=selection)
                state=self.heading(state)
                action,t=self.runtime.infer(build_observation(state,self.runtime.spec,self.history))
                torque=[float(x) for x in t]
                if self.profile in (7,9):
                    from robot_interface.observation import action_to_command
                    _,offset=action_to_command(action,self.runtime.spec,state.get('leg_reference_offset_m'))
                    hips=[float(q+z) for q,z in zip(offset,self.runtime.spec['hip_zero_rad'])]
                if self.profile==8:
                    from robot_interface.observation import action_to_command
                    _,h=action_to_command(action,self.runtime.spec)
                    hips=[float(t) for t in h]
            except (ValueError,RuntimeError) as exc:
                self.last_gate=['policy_error:'+str(exc)]
                if self.actuating and self.run_started:self.run_abort_reason=self.last_gate[0]
                return None
            self.counts['inferences']+=1
        spent=(time.perf_counter()-started)*1000
        computation={'compute_ms':spent,'requested_torque_nm':torque,
                     'reference_sequence':self.full_frame.sequence,**budget}
        if self.profile in (7,9):computation['requested_hip_target_rad']=hips
        if self.profile==9 and self.runtime is not None:
            from robot_interface.leg_motion import commanded_lengths
            computation.update(command_velocity_m_s=state['command_velocity_m_s'],
                               command_yaw_rate_rad_s=state['command_yaw_rate_rad_s'],
                               command_heading_rad=state['command_heading_rad'],
                               command_xy_m=state['command_xy_m'],
                               odometry_xy_m=state['odometry_xy_m'],
                               odometry_path_error_body_m=state['odometry_path_error_body_m'],
                               command_position_m=state['command_position_m'],
                               requested_leg_length_m=commanded_lengths(action[0,2:],self.runtime.spec,
                                   state.get('leg_reference_offset_m')).tolist())
            if self.runtime.spec.get('leg_motion'):
                from robot_interface.leg_motion import measured_lengths
                computation.update(leg_motion_program=state['leg_motion_program'],
                    leg_reference_offset_m=state['leg_reference_offset_m'],
                    leg_reference_velocity_m_s=state['leg_reference_velocity_m_s'],
                    leg_motion_elapsed_s=state['leg_motion_elapsed_s'],
                    leg_motion_program_elapsed_s=state['leg_motion_program_elapsed_s'],
                    leg_motion_cancelled=state['leg_motion_cancelled'],
                    estimated_leg_length_m=measured_lengths(self.full['hip_position_rad'],self.runtime.spec).tolist())
                if self.motion_remote is not None:
                    computation['leg_motion_remote']=state['leg_motion_remote']
        if self.profile==8:computation['requested_hip_torque_nm']=hips
        if self.probe is not None:
            self.last_probe_command={**computation,'source':'wheel_probe',
                                     'elapsed_s':self.probe.elapsed(at)}
        else:self.last_inference=computation
        # Recheck with elapsed compute, including tests using an injected local clock.
        self.last_gate,_=self.gates(at+spent/1000,queued_ms)
        if self.last_gate or self.mode=='shadow':
            if self.actuating and self.run_started:self.run_abort_reason=';'.join(self.last_gate)
            return None
        f,s=self.full_frame,self.full
        return self.command_payload.pack(f.sequence,f.timestamp_us,PROFILES[self.profile]['ttl_ms'],
                                    2 if self.actuating else 1,0,*torque,s['mode_epoch'],s['zero_epoch'],
                                    *(hips if self.profile in (7,8,9) else []))

    def begin_send(self,payload):
        if self.command_payload.unpack(payload)[3]==2:
            # A partial/failed write may still reach the MCU; attempt STOP on exit.
            self.run_started=True;self.counts['run_write_attempts']+=1

    def mark_sent(self,payload,at):
        mode=self.command_payload.unpack(payload)[3]
        self.counts[('command_stop','command_test','command_run')[mode]]+=1
        if mode==2:
            self.run_started=True;self.last_run_at=at
            if self.first_run_at is None:self.first_run_at=at
            if self.probe is not None:self.probe.mark_sent(self.command_payload.unpack(payload)[5:7],at)

    def pending_is_current(self,payload,at,queued_ms=0):
        ref,stamp,_,mode,_,_,_,epoch,zero=self.command_payload.unpack(payload)[:9]
        if mode==0:return self.session is not None and self.status is not None
        if self.run_abort_reason is not None:return False
        f,s=self.full_frame,self.full
        return (f is not None and s is not None and (ref,stamp,epoch,zero)==
                (f.sequence,f.timestamp_us,s['mode_epoch'],s['zero_epoch'])
                and not self.gates(at,queued_ms)[0])

    def snapshot(self,at=None):
        at=time.perf_counter() if at is None else at
        reasons,age=self.gates(at)
        return {'session':self.session,'profile':self.profile,'profile_confirmed_by_full_state':self.confirmed,
                'mode':self.mode,'status':self.status,'full':self.full,'diagnostic_gates':reasons,
                'age_lower_bounds':age,'timing_budget':timing_budget(self.baud,self.profile),
                'last_inference':self.last_inference,'last_probe_command':self.last_probe_command,
                'probe':self.probe.snapshot(at) if self.probe is not None else None,
                'source':self.command_source,'counts':dict(self.counts),
                'policy_ready_for_inference':not reasons and self.probe is None,
                'upper_run_gates_pass':not reasons and self.actuating,
                'control_ready':False,
                'control_blockers':['MCU_gates_and_PD_target_reached_are_authoritative',
                    'CAN_submission_is_not_measured_motor_execution']+
                    (['50Hz_link_differs_from_100Hz_training'] if PROFILES[self.profile]['hz']!=100 else []),
                'readiness':{'joint_reference_valid':bool(self.full and self.full['reference_mask']==15
                    and self.full['hip_model_valid_mask']==15),
                    'full_observation_valid':bool(self.full and self.full['flags']&2),
                    'hip_output_enabled':bool(self.full and self.full['flags']&4),
                    'wheel_output_enabled':bool(self.full and self.full['flags']&8),
                    'hip_stance_ready_available_on_wire':self.profile in (7,8,9),
                    'pd_target_reached_available_on_wire':False},
                'run_abort_reason':self.run_abort_reason,'wheel_output_seen':self.wheel_output_seen,
                'run_send_rate_hz':((self.counts['command_run']-1)/(self.last_run_at-self.first_run_at)
                    if self.first_run_at is not None and self.last_run_at>self.first_run_at else None),
                'motor_commands_sent':bool(self.counts['command_stop'] or self.counts['command_run']),
                'RUN_commands_sent':self.counts['command_run']>0,
                'command_acceptance_known':False}


def serve_full(channel,args):
    service_start=time.perf_counter()
    probe_mode=args.mode in ('wheel-probe','friction-test')
    seconds=(args.seconds if args.mode=='friction-test' else
             service_seconds(args.seconds) if probe_mode else args.seconds)
    deadline=service_start+seconds if probe_mode else None
    if probe_mode and args.policy_dir:raise ValueError('wheel-probe does not accept a policy')
    log_full_state=probe_mode or bool(getattr(args,'log_full_state',False))
    if log_full_state and args.mode not in ('monitor','wheel-probe','friction-test'):
        raise ValueError('--log-full-state is available only in monitor/wheel-probe mode')
    runtime=None
    if args.policy_dir:
        from robot_interface.observation import MOTOR_SCHEMAS, load_spec
        from robot_interface.policy_runtime import PolicyRuntime
        spec=load_spec(args.policy_dir/'policy_spec.json')
        if spec['observation_schema'] not in MOTOR_SCHEMAS:
            raise ValueError('Full-state requires a motor-directions policy')
        runtime=PolicyRuntime(args.policy_dir/'policy.onnx',spec,**({'hardware_profile':args.profile} if args.profile in (7,8,9) else {}))
    monitor=FullMonitor(args.profile,args.baud,args.mode,runtime,
                        probe_wheel=getattr(args,'probe_wheel',None),
                        probe_peak_nm=getattr(args,'probe_peak_nm',None),
                        friction=getattr(args,'friction',None))
    if args.mode=='run':
        # Complete first-use ONNX setup before any live RUN can be generated.
        import numpy as np
        runtime.infer(np.zeros((1,runtime.n),dtype=np.float32))
    parser=Parser();start=time.perf_counter();next_print=start;tx_free=start
    exit_reason='duration_complete';stop_result=None
    args.log.parent.mkdir(parents=True,exist_ok=True)
    with args.log.open('a',encoding='utf-8') as log,precise_waits():
        def record(kind,value):
            log.write(json.dumps({'host_monotonic_us':time.perf_counter_ns()//1000,'kind':kind,
                                 'source':monitor.command_source,**value},ensure_ascii=False)+'\n')
        def record_full(frame,received_us,processing_status,decoded=None):
            error=None
            if decoded is None:
                try:decoded=monitor.decode_state(frame.payload)
                except (ValueError,struct.error) as exc:error=str(exc)
            # Complete-frame handling time on the host, not MCU or UART hardware
            # arrival time. Per-frame records wait for the normal buffered flush.
            record('full_state',{'host_receive_monotonic_us':received_us,
                'session':frame.session,'sequence':frame.sequence,'sample_time_us':frame.timestamp_us,
                'processing_status':processing_status,'decode_error':error,'full':decoded})
        def send(frame):
            nonlocal tx_free
            raw=frame.encode();begin=time.perf_counter();channel.send(raw)
            tx_free=max(tx_free,begin)+wire_ms(len(raw),args.baud)/1000
        def send_command(payload):
            first_probe=probe_mode and monitor.probe.started_at is None and monitor.command_payload.unpack(payload)[3]==2
            monitor.begin_send(payload)
            frame=monitor.reply(monitor.command_kind,payload)
            send(frame)
            at=time.perf_counter();monitor.mark_sent(payload,at)
            ref,stamp,ttl,mode,reason,right,left,epoch,zero=monitor.command_payload.unpack(payload)[:9]
            record('command_sent',{'session':frame.session,'sequence':frame.sequence,'mode':mode,
                'reference_sequence':ref,'reference_sample_us':stamp,'ttl_ms':ttl,
                'wheel_torque_nm':[right,left],'mode_epoch':epoch,'zero_epoch':zero,
                'accepted_by_mcu':None,'executed_by_motor':None})
            if first_probe:record('probe_started',{'reason':'first_RUN_written','probe':monitor.probe.snapshot(at)})
        def ingest(data):
            before=dict(parser.stats)
            frames=parser.feed(data)
            if any(parser.stats[k]!=before[k] for k in ('bad_header','bad_crc','partial_timeout')):
                monitor.clear_full('parser_error')
                # Frame list has no byte offsets: a CRC failure may follow a valid
                # frame in the same read. Discard this batch to avoid reviving it.
                if log_full_state:
                    for frame in frames:
                        if frame.kind==monitor.state_kind:
                            record_full(frame,time.perf_counter_ns()//1000,'parser_batch_discarded')
                return
            for frame in frames:
                if log_full_state and frame.kind==monitor.state_kind:
                    received_us=time.perf_counter_ns()//1000
                    old_full,old_invalid=monitor.counts['full'],monitor.counts['invalid']
                for reply in monitor.receive(frame):send(reply)
                if log_full_state and frame.kind==monitor.state_kind:
                    accepted=monitor.counts['full']!=old_full
                    outcome='accepted' if accepted else ('invalid' if monitor.counts['invalid']!=old_invalid else 'rejected')
                    record_full(frame,received_us,outcome,monitor.full if accepted else None)
        def stop_and_observe():
            monitor.stopping=True
            result={'attempted':True,'packet_written':False,'outputs_disabled_observed':False}
            if monitor.session is None:
                result['error']='session_unknown';return result
            try:
                sent_at=time.perf_counter()
                send_command(monitor.stop_payload())
                result['packet_written']=True
                until=time.perf_counter()+.25
                if deadline is not None:until=min(until,deadline)
                while time.perf_counter()<until:
                    ingest(channel.receive(.005))
                    s,f=monitor.status,monitor.full
                    if (s is not None and f is not None and monitor.status_at>=sent_at
                        and monitor.full_at>=sent_at and s['mode']==0 and not s['rl_requested']
                        and not s['output_enabled'] and not f['flags']&12):
                        result['outputs_disabled_observed']=True;break
            except (Exception,KeyboardInterrupt) as exc:
                result['error']=type(exc).__name__+': '+str(exc)
            return result
        record('start',{'profile':args.profile,'mode':args.mode,'log_full_state':log_full_state,
                        'service_limit_seconds':seconds,
                        'probe':monitor.probe.snapshot(start) if probe_mode else None,
                        'timing_budget':timing_budget(args.baud,args.profile)})
        try:
            while (time.perf_counter()<deadline-STOP_RESERVE_SECONDS if probe_mode
                   else not seconds or time.perf_counter()-start<seconds):
                ingest(channel.receive(.001))
                now=time.perf_counter()
                if probe_mode and now>=deadline-STOP_RESERVE_SECONDS:break
                payload=monitor.prepare(now,max(0,tx_free-now)*1000)
                if payload is not None:
                    # Do not send a completed inference over a newer transition/state.
                    pending=channel.receive(0)
                    if pending:ingest(pending)
                    now=time.perf_counter()
                    if probe_mode and now>=deadline-STOP_RESERVE_SECONDS:break
                    if monitor.pending_is_current(payload,now,max(0,tx_free-now)*1000):
                        send_command(payload)
                    else:
                        monitor.counts['discarded_prepared']=monitor.counts.get('discarded_prepared',0)+1
                        if args.mode=='stop':monitor.stop_sent=False
                for event in getattr(monitor.probe,'drain_events',list)():record('friction_event',event)
                if monitor.actuating and monitor.run_abort_reason is not None:
                    exit_reason=monitor.run_abort_reason;break
                if probe_mode and monitor.probe.complete:
                    exit_reason='wheel_probe_complete';break
                now=time.perf_counter()
                if now>=next_print:
                    snap=monitor.snapshot(now);record('snapshot',snap)
                    log.flush();print(json.dumps(snap,ensure_ascii=False),flush=True);next_print=now+.5
            if probe_mode and exit_reason=='duration_complete':exit_reason='wheel_probe_service_timeout'
        except (Exception,KeyboardInterrupt) as exc:
            exit_reason=type(exc).__name__+': '+str(exc)
            try:record('disconnect',{'reason':exit_reason})
            except OSError:pass
        finally:
            if monitor.actuating and monitor.run_started:stop_result=stop_and_observe()
            try:channel.close()
            finally:
                result={'counts':monitor.counts,'parser':parser.stats,'exit_reason':exit_reason,
                    'stop_result':stop_result,'snapshot':monitor.snapshot(),
                    'motor_commands_sent':bool(monitor.counts['command_stop'] or monitor.counts['command_run']),
                    'RUN_commands_sent':monitor.counts['command_run']>0,
                    'command_acceptance_known':False}
                record('end',result)
    return result
