"""Single, bounded suspended-wheel diagnostic using the existing policy contract."""
import math
import time

from .full_v2 import COMMAND_PAYLOAD
from .ground_runtime import GroundMonitor


AIRBORNE_LIMITS = {
    'policy_hz': 100,
    'wheel_torque_cap_nm': .8,
    'wheel_torque_slew_nm_s': 1.5,
    'wheel_speed_stop_rad_s': 6.,
    'running_tilt_deg': 8.,
    'startup_tilt_deg': 3.,
    'run_duration_s': 5.,
    'max_slew_dt_s': .02,
    'wait_for_tilt_s': 30.,
    'tilt_trigger_deg': 1.,
}


class AirborneMonitor(GroundMonitor):
    """Keep ground interlocks, but limit one airborne trial and its wire torque."""

    def __init__(self, runtime):
        self.first_run_attempt_at = None
        self.active_run_at = None
        self.tilt_reference_pitch_rad = None
        self.last_limited_sent_at = None
        self.last_limited_sent_torque_nm = (0., 0.)
        self._prepared_payload = None
        self._prepared_activation = False
        self._prepared_pitch_rad = None
        super().__init__(runtime)

    def completion_reason(self, at=None):
        at = time.perf_counter() if at is None else at
        if self.active_run_at is not None:
            if at - self.active_run_at >= AIRBORNE_LIMITS['run_duration_s']:
                return 'airborne_duration_complete'
        elif (self.first_run_attempt_at is not None and
              at - self.first_run_attempt_at >= AIRBORNE_LIMITS['wait_for_tilt_s']):
            return 'airborne_wait_timeout'
        return None

    def duration_complete(self, at=None):
        return self.completion_reason(at) is not None

    def _tilt_delta_deg(self, pitch=None):
        if self.tilt_reference_pitch_rad is None:
            return None
        if pitch is None:
            if self.full is None:
                return None
            pitch = self.full['rpy_rad'][1]
        return math.degrees(pitch - self.tilt_reference_pitch_rad)

    def _airborne_limit_reasons(self):
        reasons = []
        if self.full:
            if max(map(abs, self.full['rpy_rad'][:2])) >= math.radians(AIRBORNE_LIMITS['running_tilt_deg']):
                reasons.append('airborne_tilt_limit')
            if max(map(abs, self.full['wheel_velocity_rad_s'])) >= AIRBORNE_LIMITS['wheel_speed_stop_rad_s']:
                reasons.append('airborne_wheel_speed_limit')
        return reasons

    def _posture_stable(self):
        return (super()._posture_stable() and
                max(map(abs, self.full['rpy_rad'][:2])) <= math.radians(AIRBORNE_LIMITS['startup_tilt_deg']))

    def gates(self, at, queued_ms=0):
        reasons, budget = super().gates(at, queued_ms)
        # Report the stricter airborne thresholds, including extreme values.
        reasons = [r for r in reasons if r not in ('ground_tilt_limit', 'ground_wheel_speed_limit')]
        reasons.extend(self._airborne_limit_reasons())
        return reasons, budget

    def receive(self, frame, at=None):
        old_full = self.counts['full']
        replies = super().receive(frame, at)
        # Inspect every accepted FULL before another frame in this read can
        # replace it. Do not let a later recovered speed/attitude undo a stop.
        if (self.counts['full'] != old_full and not self.stopping and not self.normal_off_requested
                and (self.run_started or self.full['flags'] & (4 | 8 | 32))):
            reasons = self._airborne_limit_reasons()
            if reasons:
                self.run_abort_reason = self.run_abort_reason or ';'.join(reasons)
                self.last_gate = reasons
                self.phase = 'FAULT'
        return replies

    def prepare(self, at=None, queued_ms=0):
        at = time.perf_counter() if at is None else at
        self._prepared_payload = None
        self._prepared_activation = False
        self._prepared_pitch_rad = None
        if self.duration_complete(at):
            return None
        payload = super().prepare(at, queued_ms)
        if payload is None:
            return None
        values = list(COMMAND_PAYLOAD.unpack(payload))
        if values[3] != 2:
            return payload
        raw_torque = list((self.last_inference or {}).get('requested_torque_nm', values[5:7]))
        pitch = float(self.full['rpy_rad'][1])
        tilt_delta = self._tilt_delta_deg(pitch)
        activate = (self.active_run_at is None and tilt_delta is not None and
                    abs(tilt_delta) >= AIRBORNE_LIMITS['tilt_trigger_deg'])
        active = self.active_run_at is not None or activate
        dt = (1. / AIRBORNE_LIMITS['policy_hz'] if self.last_limited_sent_at is None else
              min(max(0., at - self.last_limited_sent_at), AIRBORNE_LIMITS['max_slew_dt_s']))
        step = AIRBORNE_LIMITS['wheel_torque_slew_nm_s'] * dt
        cap = AIRBORNE_LIMITS['wheel_torque_cap_nm']
        for i, previous in enumerate(self.last_limited_sent_torque_nm):
            if active:
                target = min(cap, max(-cap, values[5 + i]))
                values[5 + i] = min(previous + step, max(previous - step, target))
            else:
                # RUN keeps the existing leg-PD/feedback lifecycle alive while
                # waiting for the operator's measured tilt, with zero wheels.
                values[5 + i] = 0.
        limited_payload = COMMAND_PAYLOAD.pack(*values)
        # Log and later remember the exact float32 values placed on the wire.
        limited = list(COMMAND_PAYLOAD.unpack(limited_payload)[5:7])
        self.last_inference.update(raw_policy_torque_nm=raw_torque,
                                   requested_torque_nm=limited,
                                   limited_wheel_torque_nm=limited,
                                   torque_slew_dt_s=dt,
                                   airborne_stage='active' if active else 'waiting_for_tilt',
                                   tilt_delta_deg=0. if tilt_delta is None else tilt_delta)
        self._prepared_payload = limited_payload
        self._prepared_activation = activate
        self._prepared_pitch_rad = pitch
        return limited_payload

    def begin_send(self, payload):
        run = COMMAND_PAYLOAD.unpack(payload)[3] == 2
        if run:
            if payload != self._prepared_payload:
                raise ValueError('Airborne RUN must match its prepared tilt/torque candidate')
            now = time.perf_counter()
            if self.first_run_attempt_at is None:
                # Fix the reference to this command's FULL, not a rolling pose.
                self.first_run_attempt_at = now
                self.tilt_reference_pitch_rad = self._prepared_pitch_rad
            if self.active_run_at is None and self._prepared_activation:
                # A discarded/superseded candidate never starts the active timer.
                # A partial write still counts as an attempt and requires STOP.
                self.active_run_at = now
        super().begin_send(payload)
        if run:
            self.phase = 'RUN' if self.active_run_at is not None else 'WAIT_TILT'

    def mark_sent(self, payload, at):
        super().mark_sent(payload, at)
        values = COMMAND_PAYLOAD.unpack(payload)
        if values[3] == 2:
            self.last_limited_sent_torque_nm = tuple(values[5:7])
            self.last_limited_sent_at = at

    def pending_is_current(self, payload, at, queued_ms=0):
        return (not self.duration_complete(at) and
                (COMMAND_PAYLOAD.unpack(payload)[3] != 2 or payload == self._prepared_payload) and
                super().pending_is_current(payload, at, queued_ms))

    def finish_normal_stop(self):
        if self.run_abort_reason or not self.normal_off_requested:
            raise RuntimeError('Only confirmed operator OFF may finish an airborne trial')
        self.normal_cycles_completed += int(self.run_started)
        self.needs_stop = False
        self.normal_off_requested = False
        self.stopping = True
        self.phase = 'COMPLETE'

    def snapshot(self, at=None):
        at = time.perf_counter() if at is None else at
        result = super().snapshot(at)
        result.update(control_mode='airborne', airborne_limits=dict(AIRBORNE_LIMITS),
                      startup_tilt_deg=AIRBORNE_LIMITS['startup_tilt_deg'],
                      running_tilt_deg=AIRBORNE_LIMITS['running_tilt_deg'],
                      running_wheel_speed_rad_s=AIRBORNE_LIMITS['wheel_speed_stop_rad_s'],
                      first_run_attempt_at=self.first_run_attempt_at,
                      active_run_at=self.active_run_at,
                      tilt_reference_pitch_rad=self.tilt_reference_pitch_rad,
                      tilt_delta_deg=self._tilt_delta_deg(),
                      airborne_stage=('active' if self.active_run_at is not None else
                                      'waiting_for_tilt' if self.first_run_attempt_at is not None else
                                      'not_started'),
                      airborne_duration_complete=self.duration_complete(at),
                      airborne_completion_reason=self.completion_reason(at))
        if self.duration_complete(at):
            result['policy_ready_for_inference'] = False
            result['upper_run_gates_pass'] = False
        return result
