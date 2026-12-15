"""One ground run with explicit torque/speed bounds and optional trial limits."""
import math
import time

from .ground_runtime import GroundMonitor


GROUND_TRIAL_LIMITS = {
    'policy_hz': 100,
    'wheel_torque_cap_nm': .8,
    'wheel_speed_stop_rad_s': 20.,
    'startup_tilt_deg': None,
    'running_tilt_deg': None,
    'run_duration_s': None,
    'wheel_radius_m': .03860195637,
}


def trial_limits(profile, *, continuous=False):
    limits = dict(GROUND_TRIAL_LIMITS)
    if profile in (8,9):
        limits.update(startup_tilt_deg=3., startup_body_rate_rad_s=.15,
                      running_tilt_deg=20., run_duration_s=30.)
    if continuous:
        limits['run_duration_s'] = None
    return limits


class GroundTrialMonitor(GroundMonitor):
    """Keep policy observations intact; cap torque without a WAIT or slow ramp."""

    def __init__(self, runtime, *, continuous=False):
        self.trial_started_at = None
        super().__init__(runtime)
        self.limits = trial_limits(self.profile, continuous=continuous)

    def completion_reason(self, at=None):
        at = time.perf_counter() if at is None else at
        duration = self.limits['run_duration_s']
        if (duration is not None and self.trial_started_at is not None and
                at - self.trial_started_at >= duration):
            return 'ground_trial_duration_complete'
        return None

    def duration_complete(self, at=None):
        return self.completion_reason(at) is not None

    def _trial_limit_reasons(self):
        reasons = []
        if self.full:
            tilt_limit = self.limits['running_tilt_deg']
            if tilt_limit is not None and max(map(abs, self.full['rpy_rad'][:2])) >= math.radians(tilt_limit):
                reasons.append('ground_trial_tilt_limit')
            if max(map(abs, self.full['wheel_velocity_rad_s'])) >= self.limits['wheel_speed_stop_rad_s']:
                reasons.append('ground_trial_wheel_speed_limit')
        return reasons

    def _posture_stable(self):
        full = self.full
        tilt_limit = self.limits['startup_tilt_deg']
        body_rate_limit = self.limits.get('startup_body_rate_rad_s')
        # Do not inherit GroundMonitor's implicit ten-degree startup gate when
        # this mode explicitly disables it. Joint/velocity qualification stays.
        from robot_interface.observation import remote_centered
        centered = self.profile != 9 or remote_centered(self.full['rc_channels'], self.runtime.spec)
        return (centered and all(abs(q - z) <= .15 for q, z in zip(
                    full['hip_position_rad'], self.runtime.spec['hip_zero_rad']))
                and max(map(abs, full['hip_velocity_rad_s'])) <= .5
                and max(map(abs, full['wheel_velocity_rad_s'])) <= 1.
                and (body_rate_limit is None or
                     max(map(abs, full['gyro_body_rad_s'])) <= body_rate_limit)
                and (tilt_limit is None or
                     max(map(abs, full['rpy_rad'][:2])) <= math.radians(tilt_limit)))

    def gates(self, at, queued_ms=0):
        reasons, budget = super().gates(at, queued_ms)
        reasons = [r for r in reasons if r not in ('ground_tilt_limit', 'ground_wheel_speed_limit')]
        reasons.extend(self._trial_limit_reasons())
        return reasons, budget

    def receive(self, frame, at=None):
        old_full = self.counts['full']
        replies = super().receive(frame, at)
        # Observe every accepted FULL, even if a later frame in the same read
        # returns inside the limits. During confirmed operator OFF/STOP, coasting
        # speed is not a new control fault; an earlier fault remains latched.
        if (self.counts['full'] != old_full and not self.stopping and not self.normal_off_requested
                and (self.run_started or self.full['flags'] & (4 | 8 | 32))):
            reasons = self._trial_limit_reasons()
            if reasons:
                self.run_abort_reason = self.run_abort_reason or ';'.join(reasons)
                self.last_gate = reasons
                self.phase = 'FAULT'
        return replies

    def prepare(self, at=None, queued_ms=0):
        at = time.perf_counter() if at is None else at
        if self.duration_complete(at):
            return None
        payload = super().prepare(at, queued_ms)
        if payload is not None and self.command_payload.unpack(payload)[3] == 2:
            raw = list(self.last_inference['requested_torque_nm'])
            values = list(self.command_payload.unpack(payload))
            cap = self.limits['wheel_torque_cap_nm']
            values[5:7] = [min(cap, max(-cap, torque)) for torque in values[5:7]]
            payload = self.command_payload.pack(*values)
            limited = list(self.command_payload.unpack(payload)[5:7])
            self.last_inference.update(raw_policy_torque_nm=raw,
                                       requested_torque_nm=limited,
                                       limited_wheel_torque_nm=limited)
        # No WAIT_TILT, torque ramp, or velocity observation/history alteration.
        return payload

    def begin_send(self, payload):
        if self.command_payload.unpack(payload)[3] == 2 and self.trial_started_at is None:
            # Preparing/discarding a candidate does not consume the trial.
            # A partial write is an attempt and therefore starts this deadline.
            self.trial_started_at = time.perf_counter()
        super().begin_send(payload)

    def pending_is_current(self, payload, at, queued_ms=0):
        return (not self.duration_complete(at) and
                super().pending_is_current(payload, at, queued_ms))

    def finish_normal_stop(self):
        if self.run_abort_reason or not self.normal_off_requested:
            raise RuntimeError('Only confirmed operator OFF may finish a ground trial')
        self.normal_cycles_completed += int(self.run_started)
        self.needs_stop = False
        self.normal_off_requested = False
        self.stopping = True
        self.phase = 'COMPLETE'

    def snapshot(self, at=None):
        at = time.perf_counter() if at is None else at
        result = super().snapshot(at)
        result.update(control_mode='ground_trial', ground_trial_limits=dict(self.limits),
                      startup_tilt_deg=self.limits['startup_tilt_deg'],
                      startup_body_rate_rad_s=self.limits.get('startup_body_rate_rad_s'),
                      running_tilt_deg=self.limits['running_tilt_deg'],
                      running_wheel_speed_rad_s=self.limits['wheel_speed_stop_rad_s'],
                      speed_control='overspeed_stop_only',
                      trial_started_at=self.trial_started_at,
                      trial_elapsed_s=(None if self.trial_started_at is None else
                                       max(0., at - self.trial_started_at)),
                      ground_trial_duration_complete=self.duration_complete(at),
                      ground_trial_completion_reason=self.completion_reason(at),
                      wheel_speed_stop_equivalent_m_s=(self.limits['wheel_speed_stop_rad_s'] *
                                                      self.limits['wheel_radius_m']))
        if self.duration_complete(at):
            result['policy_ready_for_inference'] = False
            result['upper_run_gates_pass'] = False
        return result
