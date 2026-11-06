"""Airborne wheel friction test: breakaway ramps and low-speed speed holds.

Both wheels run their own sequence in parallel (airborne, so they do not
interact). Between segments the wheel gets zero torque, not STOP, so one RUN
session covers the whole test. Torques are commanded output-shaft N·m, the
same units the policy sends; they are not measured shaft torque.
"""
import math
import statistics

MAX_PEAK_TORQUE_NM = .8
SPEED_STOP_RAD_S = 25.

BREAK_SPEED_RAD_S = .3     # direction*speed above this ...
BREAK_FRAMES = 3           # ... for this many consecutive frames = breakaway
NO_BREAK_HOLD_S = .3       # hold at peak before recording no breakaway
INDEX_SPEED_RAD_S = 2.     # after breakaway, turn to the next test angle
INDEX_TIMEOUT_S = 3.
SETTLE_SPEED_RAD_S = .05
SETTLE_STILL_S = .2
SETTLE_TIMEOUT_S = 3.
HOLD_MEASURE_FRACTION = .5 # last half of each speed hold is averaged
KP_NM_PER_RAD_S = .05
KI_NM_PER_RAD = .25
DT_MAX_S = .05

WHEELS = ('right', 'left')


def _check_positive(name, value, upper=math.inf):
    if not math.isfinite(value) or not 0 < value <= upper:
        raise ValueError(f'{name} must be finite and in (0, {upper}]')


class WheelSequence:
    def __init__(self, index, directions, trials, ramp, peak, speeds, hold, phase):
        self.index, self.name = index, WHEELS[index]
        self.ramp, self.peak, self.hold, self.trials = ramp, peak, hold, trials
        self.steps = []
        for d in directions:
            if phase in ('all', 'breakaway'):
                for k in range(trials):
                    self.steps += [('breakaway', d, k), ('settle', d, None)]
            if phase in ('all', 'speed'):
                for w in speeds:
                    self.steps += [('hold', d, w), ('settle', d, None)]
        self.position = 0
        self.angle = 0.
        self.last_torque = 0.
        self.breakaways = {1: [], -1: []}
        self._enter(None)

    @property
    def done(self):
        return self.position >= len(self.steps)

    def max_seconds(self):
        total = 0.
        for kind, _, _ in self.steps:
            if kind == 'breakaway':
                total += self.peak / self.ramp + NO_BREAK_HOLD_S + INDEX_TIMEOUT_S
            elif kind == 'hold':
                total += self.hold
            else:
                total += SETTLE_TIMEOUT_S
        return total

    def _enter(self, at):
        self.t0 = at
        self.stage = 'ramp'
        self.run = 0
        self.onset = None
        self.start_angle = self.angle
        self.integral = 0.
        self.samples = []
        self.still_since = None
        self.peak_since = None

    def _next(self, at, events, event=None):
        if event is not None:
            events.append({'wheel': self.name, **event})
        self.position += 1
        self._enter(at)

    def _pi(self, target, w, dt, feedforward=0.):
        error = target - w
        self.integral = max(-self.peak, min(self.peak, self.integral + KI_NM_PER_RAD * error * dt))
        return max(-self.peak, min(self.peak, feedforward + KP_NM_PER_RAD_S * error + self.integral))

    def step(self, at, w, dt, events):
        """Return the commanded torque for this wheel at host time `at`."""
        self.angle += w * dt
        if self.done:
            return 0.
        if self.t0 is None:
            self.t0 = at
        kind, d, arg = self.steps[self.position]
        t = at - self.t0

        if kind == 'settle':
            if abs(w) >= SETTLE_SPEED_RAD_S:
                self.still_since = None
            elif self.still_since is None:
                self.still_since = at
            if self.still_since is not None and at - self.still_since >= SETTLE_STILL_S:
                self._next(at, events)
            elif t >= SETTLE_TIMEOUT_S:
                self._next(at, events, {'event': 'settle_timeout', 'direction': d, 'speed_rad_s': w})
            return self._remember(0.)

        if kind == 'breakaway':
            if self.stage == 'ramp':
                torque = d * min(self.peak, self.ramp * t)
                if d * w > BREAK_SPEED_RAD_S:
                    self.run += 1
                    # The previous command is what got the wheel moving.
                    if self.run == 1:
                        self.onset = abs(self.last_torque)
                    if self.run >= BREAK_FRAMES:
                        self.breakaways[d].append(self.onset)
                        events.append({'wheel': self.name, 'event': 'breakaway', 'direction': d,
                                       'trial': arg, 'torque_nm': self.onset,
                                       'angle_rad': self.angle % (2 * math.pi), 'host_s': at})
                        self.stage = 'index'
                        self.integral = d * .6 * self.onset
                        self.index_t0 = at
                else:
                    self.run = 0
                if self.stage == 'ramp' and abs(torque) >= self.peak:
                    self.peak_since = at if self.peak_since is None else self.peak_since
                    if at - self.peak_since >= NO_BREAK_HOLD_S:
                        self._next(at, events, {'event': 'no_breakaway', 'direction': d, 'trial': arg,
                                                'torque_nm': self.peak,
                                                'angle_rad': self.angle % (2 * math.pi), 'host_s': at})
                        return self._remember(0.)
                if self.stage == 'ramp':
                    return self._remember(torque)
            # index: turn 1/trials of a revolution so the next trial starts elsewhere.
            if abs(self.angle - self.start_angle) >= 2 * math.pi / self.trials or at - self.index_t0 >= INDEX_TIMEOUT_S:
                self._next(at, events)
                return self._remember(0.)
            return self._remember(self._pi(d * INDEX_SPEED_RAD_S, w, dt))

        # hold: PI speed control; average the last part of the window.
        if t >= self.hold:
            if self.samples:
                taus = [s[0] for s in self.samples]
                ws = [s[1] for s in self.samples]
                events.append({'wheel': self.name, 'event': 'speed_hold', 'direction': d,
                               'target_rad_s': d * arg, 'mean_speed_rad_s': statistics.fmean(ws),
                               'speed_std_rad_s': statistics.pstdev(ws),
                               'mean_torque_nm': statistics.fmean(taus),
                               'torque_std_nm': statistics.pstdev(taus),
                               'samples': len(ws), 'host_s': at})
            self._next(at, events)
            return self._remember(0.)
        if self.stage == 'ramp':
            # Start from the measured breakaway so the wheel frees immediately,
            # then let the PI pull down to whatever holds the target speed.
            seed = self.breakaways[d]
            self.integral = d * (statistics.median(seed) if seed else .3)
            self.stage = 'hold'
        torque = self._pi(d * arg, w, dt)
        if t >= self.hold * (1 - HOLD_MEASURE_FRACTION):
            # Stored in the test direction, so both directions read positive.
            self.samples.append((d * torque, d * w))
        return self._remember(torque)

    def _remember(self, torque):
        self.last_torque = torque
        return torque


class FrictionTest:
    """Same interface as WheelProbe so FullMonitor can drive it."""

    def __init__(self, wheel='both', directions='both', phase='all', trials=8,
                 ramp_nm_s=.2, peak_nm=.8, speeds=(.5, 1., 2., 4., 8.), hold_s=3.):
        if wheel not in ('right', 'left', 'both'):
            raise ValueError('friction wheel must be right, left or both')
        if directions not in ('pos', 'neg', 'both'):
            raise ValueError('friction direction must be pos, neg or both')
        if phase not in ('all', 'breakaway', 'speed'):
            raise ValueError('friction phase must be all, breakaway or speed')
        if not isinstance(trials, int) or not 1 <= trials <= 36:
            raise ValueError('friction trials must be 1..36')
        _check_positive('ramp', ramp_nm_s, 2.)
        _check_positive('peak', peak_nm, MAX_PEAK_TORQUE_NM)
        _check_positive('hold', hold_s, 30.)
        for w in speeds:
            _check_positive('speed', w, SPEED_STOP_RAD_S / 2)
        self.wheel, self.peak_nm = wheel, peak_nm
        self.config = {'wheel': wheel, 'directions': directions, 'phase': phase, 'trials': trials,
                       'ramp_nm_s': ramp_nm_s, 'peak_nm': peak_nm, 'speeds_rad_s': list(speeds),
                       'hold_s': hold_s, 'speed_stop_rad_s': SPEED_STOP_RAD_S,
                       'break_speed_rad_s': BREAK_SPEED_RAD_S, 'break_frames': BREAK_FRAMES,
                       'kp': KP_NM_PER_RAD_S, 'ki': KI_NM_PER_RAD}
        signs = {'pos': (1,), 'neg': (-1,), 'both': (1, -1)}[directions]
        chosen = [i for i, n in enumerate(WHEELS) if wheel in (n, 'both')]
        self.sequences = [WheelSequence(i, signs, trials, ramp_nm_s, peak_nm, speeds, hold_s, phase)
                          for i in chosen]
        self.started_at = None
        self.last_at = None
        self.complete = False
        self.events = []

    def max_seconds(self):
        return max(s.max_seconds() for s in self.sequences)

    def elapsed(self, at):
        return 0. if self.started_at is None else max(0., at - self.started_at)

    def torque(self, at, state=None):
        if self.complete or state is None:
            return [0., 0.]
        dt = 0. if self.last_at is None else min(DT_MAX_S, max(0., at - self.last_at))
        self.last_at = at
        torque = [0., 0.]
        for s in self.sequences:
            torque[s.index] = s.step(at, state['wheel_velocity_rad_s'][s.index], dt, self.events)
        return torque

    def mark_sent(self, torque, at):
        if self.started_at is None:
            self.started_at = at
        elif all(s.done for s in self.sequences) and all(t == 0 for t in torque):
            self.complete = True

    def drain_events(self):
        events, self.events = self.events, []
        return events

    @staticmethod
    def speed_limit_reached(velocity, valid_mask=3):
        return any(valid_mask & (1 << i) and abs(v) >= SPEED_STOP_RAD_S
                   for i, v in enumerate(velocity))

    def snapshot(self, at):
        return {'source': 'friction_test', 'started': self.started_at is not None,
                'elapsed_s': self.elapsed(at), 'complete': self.complete,
                'progress': {s.name: f'{s.position}/{len(s.steps)}' for s in self.sequences},
                'max_seconds': self.max_seconds(), **self.config}
