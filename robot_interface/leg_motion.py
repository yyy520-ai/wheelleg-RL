"""Bounded leg-motion references shared by simulation and the Pi (no physics imports)."""
import copy
import numpy as np

FIELDS = ['right_leg_reference_offset_m', 'left_leg_reference_offset_m',
          'right_leg_reference_velocity_m_s', 'left_leg_reference_velocity_m_s']
SCALES = [250., 250., 150., 150.]
ACTION_SCHEMA = 'wheel_torque_leg_reference_residual_v1'
CONTRACT = {'schema': 'leg_motion_reference_v1', 'max_amplitude_m': .003,
            'period_range_s': [4., 10.], 'start_s': 5., 'ramp_s': 2.,
            'max_duration_s': 60., 'modes': ['off', 'heave', 'sway'],
            'combination': 'reference_plus_asymmetric_headroom_residual',
            'observation_fields': FIELDS, 'observation_scale': SCALES}
DANCE_ACTION_SCHEMA = 'wheel_torque_leg_reference_residual_v2'
DANCE_CONTRACT = {**copy.deepcopy(CONTRACT), 'schema': 'leg_motion_reference_v2',
                  'max_amplitude_m': .005, 'period_range_s': [6., 10.],
                  'combination': 'reference_plus_fixed_residual_span', 'residual_span_m': .008}


def is_dance(spec):
    return spec.get('leg_motion', {}).get('schema') == DANCE_CONTRACT['schema']


def motion_action_schema(spec):
    return DANCE_ACTION_SCHEMA if is_dance(spec) else ACTION_SCHEMA


def enable_motion(spec, *, dance=False):
    """Return a new contract; a saved deployed spec is never mutated."""
    result = copy.deepcopy(spec)
    if result.get('leg_motion'):
        raise ValueError('Leg motion is already enabled')
    result['leg_motion'] = copy.deepcopy(DANCE_CONTRACT if dance else CONTRACT)
    result['action_schema'] = DANCE_ACTION_SCHEMA if dance else ACTION_SCHEMA
    result['observation_fields'] += FIELDS
    result['observation_scale'] += SCALES
    return result


def validate_contract(spec):
    contract = DANCE_CONTRACT if is_dance(spec) else CONTRACT
    if spec.get('leg_motion') != contract or spec.get('action_schema') != motion_action_schema(spec):
        raise ValueError('Leg-motion contract mismatch')
    if spec['observation_fields'][29:] != FIELDS or spec['observation_scale'][29:] != SCALES:
        raise ValueError('Leg-motion observation mapping mismatch')
    g = spec['leg_geometry']
    nominal, table = np.asarray(g['nominal_length_m']), np.asarray(g['length_m'])
    required = contract['max_amplitude_m']+contract['residual_span_m'] if is_dance(spec) else .006
    if np.any(nominal-table[0] < required-1e-10) or np.any(table[-1]-nominal < required-1e-10):
        raise ValueError(f'Leg motion requires at least {required*1000:g} mm of IK range per direction')


def validate_program(program, spec):
    program = dict(program or {'mode': 'off'})
    if not set(program) <= {'mode', 'amplitude_m', 'period_s', 'duration_s'}:
        raise ValueError('Unknown leg-motion program field')
    mode = program.get('mode', 'off')
    if mode == 'off':
        if set(program) != {'mode'}:
            raise ValueError('Disabled motion accepts no amplitude/period parameters')
        return {'mode': 'off'}
    if not spec.get('leg_motion'):
        raise ValueError('This policy was not trained for leg-motion commands')
    validate_contract(spec)
    contract = spec['leg_motion']
    a, p, d = (float(program.get(k, default)) for k, default in
               (('amplitude_m', .002), ('period_s', 6.), ('duration_s', 18.)))
    if (mode not in ('heave', 'sway') or not np.isfinite([a, p, d]).all() or
            not 0 < a <= contract['max_amplitude_m'] or
            not contract['period_range_s'][0] <= p <= contract['period_range_s'][1] or
            not 2*CONTRACT['ramp_s']+p <= d <= CONTRACT['max_duration_s']):
        raise ValueError(f"Motion requires amplitude (0,{contract['max_amplitude_m']*1000:g}] mm, "
                         f"period {contract['period_range_s']} s, "
                         'duration [period+4,60] s')
    return {'mode': mode, 'amplitude_m': a, 'period_s': p, 'duration_s': d}


def validate_remote_config(config, spec):
    """A spare analog DBUS channel selects bounded, one-shot motion programs."""
    if not isinstance(config, dict) or set(config) != {
            'channel','sign','amplitude_m','period_s','duration_s'}:
        raise ValueError('Invalid motion remote configuration')
    channel, sign = config['channel'], config['sign']
    if (type(channel) is not int or not 0 <= channel < 5 or type(sign) is not int or sign not in (-1,1)
            or channel in (spec['velocity_command']['rc_channel'],spec['yaw_command']['rc_channel'])):
        raise ValueError('Motion remote requires an unused RC channel [0,4] and sign +/-1')
    program=validate_program({'mode':'heave',**{k:config[k] for k in
        ('amplitude_m','period_s','duration_s')}},spec)
    return {'channel':channel,'sign':sign,**{k:v for k,v in program.items() if k!='mode'}}


class MotionRemote:
    """Neutral-armed gestures; holding a control never repeats a motion.

    Positive/negative select heave/sway. Either gesture during motion cancels;
    a new neutral and gesture are required after the two-second fade completes.
    The clock uses the same uint32 MCU sampling time as HeadingTracker.
    """
    def __init__(self, spec, config):
        self.config=validate_remote_config(config,spec)
        self.reset()

    def reset(self):
        self.timestamp=None
        self.elapsed=0.
        self.phase='idle'
        self.program={'mode':'off'}
        self.armed=False
        self.neutral_since=None
        self.candidate=0
        self.candidate_since=0.
        self.started_at=self.stopped_at=0.

    def update(self, sample_time_us, channels, *, drive_active=False, can_start=True):
        ch=np.asarray(channels,float)
        if ch.shape!=(5,) or not np.isfinite(ch).all() or np.any(abs(ch)>660):
            raise ValueError('Invalid motion remote channels')
        stamp=int(sample_time_us)
        if self.timestamp is not None:
            dt=((stamp-self.timestamp) % (1<<32))*1e-6
            if dt>.1:
                raise ValueError('Motion remote clock gap exceeds 100 ms')
            self.elapsed+=dt
        self.timestamp=stamp
        event=None
        restart=False
        if ((self.phase=='active' and self.elapsed-self.started_at>=self.config['duration_s']) or
                (self.phase=='stopping' and self.elapsed-self.stopped_at>=CONTRACT['ramp_s'])):
            event='complete' if self.phase=='active' else 'stopped'
            self.phase='idle'
            self.program={'mode':'off'}
            self.armed=False
            self.neutral_since=None
        if drive_active and self.phase=='active':
            self.phase='stopping'
            self.stopped_at=self.elapsed
            event='cancel_drive'
        axis=ch[self.config['channel']]*self.config['sign']
        direction=1 if axis>=450 else -1 if axis<=-450 else 0
        if drive_active or self.phase=='stopping':
            self.armed=False
            self.neutral_since=None
            self.candidate=0
        elif abs(axis)<=150:
            self.candidate=0
            if self.neutral_since is None:
                self.neutral_since=self.elapsed
            if self.elapsed-self.neutral_since>=.3:
                self.armed=True
        else:
            self.neutral_since=None
            if not self.armed or not direction:
                self.candidate=0
            elif direction!=self.candidate:
                self.candidate=direction
                self.candidate_since=self.elapsed
            elif self.elapsed-self.candidate_since>=.15:
                self.armed=False
                self.candidate=0
                if self.phase=='active':
                    self.phase='stopping'
                    self.stopped_at=self.elapsed
                    event='cancel_gesture'
                elif self.elapsed<CONTRACT['start_s'] or not can_start:
                    event='rejected_not_settled'
                else:
                    mode='heave' if direction>0 else 'sway'
                    self.program={'mode':mode,**{k:self.config[k] for k in
                        ('amplitude_m','period_s','duration_s')}}
                    self.phase='active'
                    self.started_at=self.elapsed
                    restart=True
                    event='start_'+mode
        return {'program':dict(self.program),'restart':restart,'cancel':self.phase=='stopping',
                'phase':self.phase,'armed':self.armed,'event':event}


def _smooth(t):
    x = float(np.clip(t, 0., 1.))
    if x >= 1.-1e-12:
        return 1.,0.
    return x*x*x*(10.-15.*x+6.*x*x), 30.*x*x*(1.-x)**2


def reference(at_s, program, spec):
    """Analytic position/rate with a quintic envelope and zero endpoints."""
    if not np.isfinite(at_s) or at_s < 0:
        raise ValueError('Motion clock must be finite and nonnegative')
    p = validate_program(program, spec)
    zero = np.zeros(2)
    if p['mode'] == 'off':
        return zero, zero.copy()
    t = at_s-CONTRACT['start_s']
    if not 0 < t < p['duration_s']:
        return zero, zero.copy()
    ramp = CONTRACT['ramp_s']
    up, du = _smooth(t/ramp)
    down, dd = _smooth((p['duration_s']-t)/ramp)
    envelope, rate = up*down, (du*down-up*dd)/ramp
    omega = 2*np.pi/p['period_s']
    position = p['amplitude_m']*envelope*np.sin(omega*t)
    velocity = p['amplitude_m']*(rate*np.sin(omega*t)+envelope*omega*np.cos(omega*t))
    signs = np.array([1., 1. if p['mode'] == 'heave' else -1.])
    return signs*position, signs*velocity


def reference_roll(offset, spec):
    """Right leg lengthening raises the right hip: negative roll in x-forward/y-left."""
    right, left = np.asarray(offset, float)
    return float(np.arctan2(left-right, spec['wheel_track_m']))


def commanded_lengths(action, spec, offset=None):
    """Preserve legacy lengths at zero reference, retain IK headroom for corrections."""
    from .leg_geometry import action_lengths
    if not spec.get('leg_motion'):
        return action_lengths(action, spec)
    nominal = np.asarray(spec['leg_geometry']['nominal_length_m'])
    ref = np.asarray(np.zeros(2) if offset is None else offset, float)
    if ref.shape != (2,) or not np.isfinite(ref).all() or np.any(abs(ref) > spec['leg_motion']['max_amplitude_m']+1e-9):
        raise ValueError('Invalid leg reference')
    a = np.asarray(action, float)
    if a.shape != (2,) or not np.isfinite(a).all():
        raise ValueError('Two finite leg residuals required')
    table = np.asarray(spec['leg_geometry']['length_m'])
    target = nominal+ref
    a = np.clip(a, -1, 1)
    if is_dance(spec):
        return target+a*spec['leg_motion']['residual_span_m']
    return target+a*np.where(a >= 0, table[-1]-target, target-table[0])


def measured_lengths(joint_offsets, spec):
    """Inverse IK lookup from all four actuated encoders; no MuJoCo on the Pi."""
    q = np.asarray(joint_offsets, float)
    if q.shape != (4,) or not np.isfinite(q).all():
        raise ValueError('Four finite joint positions required')
    g = spec['leg_geometry']
    targets, lengths = np.asarray(g['joint_targets_rad']), np.asarray(g['length_m'])
    estimates = []
    for j in range(4):
        x, y = targets[:, j], lengths[:, j//2]
        if x[0] > x[-1]:
            x, y = x[::-1], y[::-1]
        estimates.append(np.interp(q[j], x, y))
    return np.array([np.mean(estimates[:2]), np.mean(estimates[2:])])


def tracking_metrics(actual, desired, active, roll_error):
    """Joint tracking and amplitude ratio prevent a motionless actor earning a pass."""
    actual, desired, active = np.asarray(actual), np.asarray(desired), np.asarray(active, bool)
    if not active.any():
        return {'motion_active_samples': 0, 'motion_length_rmse_m': 0.,
                'motion_roll_rmse_deg': 0., 'motion_amplitude_ratio': None}
    a, d = actual[active], desired[active]
    # Project both sides together; sign reversals and phase errors reduce this ratio.
    ac, dc = a-a.mean(axis=0), d-d.mean(axis=0)
    ratios = np.sum(ac*dc,axis=0)/np.maximum(1e-12,np.sum(dc*dc,axis=0))
    return {'motion_active_samples': int(active.sum()),
            'motion_length_rmse_m': float(np.sqrt(np.mean((a-d)**2))),
            'motion_roll_rmse_deg': float(np.rad2deg(np.sqrt(np.mean(np.asarray(roll_error)[active]**2)))),
            'motion_amplitude_ratio': float(np.mean(ratios)),
            'motion_amplitude_ratio_right_left':ratios.tolist()}
