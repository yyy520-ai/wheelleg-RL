"""Bounded, one-shot wheel-current diagnostic; this is not an RL policy."""
import math

RAMP_RATE_NM_S = .4
HOLD_SECONDS = .3
PEAK_TORQUE_NM = .4
MAX_PEAK_TORQUE_NM = .8
SPEED_STOP_RAD_S = 2.0
MAX_SERVICE_SECONDS = 5.0
STOP_RESERVE_SECONDS = .4


def service_seconds(value):
    """Zero selects the diagnostic default, never an unbounded service."""
    if value == 0:
        return MAX_SERVICE_SECONDS
    if not math.isfinite(value) or not STOP_RESERVE_SECONDS < value <= MAX_SERVICE_SECONDS:
        raise ValueError('wheel-probe --seconds must be >0.4 and <=5 (0 selects 5)')
    return value


class WheelProbe:
    def __init__(self, wheel='both', peak_nm=PEAK_TORQUE_NM):
        if wheel not in ('right','left','both'):
            raise ValueError('probe wheel must be right, left or both')
        if not math.isfinite(peak_nm) or not 0 < peak_nm <= MAX_PEAK_TORQUE_NM:
            raise ValueError('probe peak must be finite and in (0, 0.8] Nm')
        self.wheel = wheel
        self.peak_nm = peak_nm
        self.ramp_seconds = peak_nm / RAMP_RATE_NM_S
        self.started_at = None
        self.complete = False

    def elapsed(self, at):
        return 0. if self.started_at is None else max(0., at - self.started_at)

    def torque(self, at, state=None):
        elapsed = self.elapsed(at)
        if self.complete or elapsed >= self.ramp_seconds + HOLD_SECONDS:
            return [0., 0.]
        torque = min(self.peak_nm, RAMP_RATE_NM_S * elapsed)
        return [torque if self.wheel in ('right','both') else 0.,
                torque if self.wheel in ('left','both') else 0.]

    def mark_sent(self, torque, at):
        # Only a completed first RUN write starts the waveform clock.
        if self.started_at is None:
            self.started_at = at
        elif self.elapsed(at) >= self.ramp_seconds + HOLD_SECONDS and all(t == 0 for t in torque):
            self.complete = True

    @staticmethod
    def speed_limit_reached(velocity, valid_mask=3):
        return any(valid_mask&(1<<i) and abs(v) >= SPEED_STOP_RAD_S
                   for i,v in enumerate(velocity))

    def snapshot(self, at):
        return {'source': 'wheel_probe', 'started': self.started_at is not None,
                'elapsed_s': self.elapsed(at), 'complete': self.complete,
                'wheel': self.wheel, 'ramp_seconds': self.ramp_seconds,
                'ramp_rate_nm_s': RAMP_RATE_NM_S, 'hold_seconds': HOLD_SECONDS,
                'peak_torque_nm': self.peak_nm, 'max_peak_torque_nm': MAX_PEAK_TORQUE_NM,
                'speed_stop_rad_s': SPEED_STOP_RAD_S}
