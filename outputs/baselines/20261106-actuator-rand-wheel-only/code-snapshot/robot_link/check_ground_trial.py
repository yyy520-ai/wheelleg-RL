"""Focused, in-memory ground-trial checks; no UART, network or hardware opened."""
from contextlib import ExitStack
from functools import partial
import math
import time
from unittest.mock import patch

import numpy as np

from . import check_ground as fixtures
from . import ground_runtime as ground
from .full_v2 import COMMAND_PAYLOAD, FULL, FULL_STATE
from .ground_trial import GROUND_TRIAL_LIMITS, GroundTrialMonitor
from .protocol_v2 import CONTROL_STATUS, HELLO, Frame, hello


def fake_time(clock):
    stack = ExitStack()
    for name, value in (('perf_counter', clock.seconds), ('perf_counter_ns', clock.nanoseconds),
                        ('monotonic', clock.seconds), ('monotonic_ns', clock.nanoseconds),
                        ('sleep', clock.sleep)):
        stack.enter_context(patch.object(time, name, value))
    return stack


class Runtime(fixtures.Runtime):
    def __init__(self):
        super().__init__()
        self.sign = 1.
        self.scale = 1.
        self.last_observation = None

    def infer(self, obs):
        self.last_observation = obs.copy()
        action, torque = super().infer(obs)
        return action*self.sign*self.scale, torque*self.sign*self.scale


def pose_payload(epoch, mode, *, pitch=0., **fields):
    values = list(FULL.unpack(fixtures.standing_payload(epoch, mode=mode, hip=mode == 2, **fields)))
    roll = fields.get('roll', 0.)
    cr, sr = math.cos(roll/2), math.sin(roll/2)
    cp, sp = math.cos(pitch/2), math.sin(pitch/2)
    values[24:28] = [cr*cp, sr*cp, cr*sp, -sr*sp]
    values[28:31] = [roll, pitch, 0.]
    values[37:40] = [math.sin(pitch), -math.sin(roll)*math.cos(pitch),
                     -math.cos(roll)*math.cos(pitch)]
    return FULL.pack(*values)


class Rig:
    def __init__(self, clock, monitor_type=GroundTrialMonitor, torque_scale=1., posture=None):
        self.clock, self.runtime = clock, Runtime()
        self.runtime.scale = torque_scale
        self.posture = posture or {}
        self.monitor = monitor_type(self.runtime)
        self.sequence = self.event = 0
        self.frame(HELLO, hello(1))
        self.status(6, 0)
        self.full(6, 0)
        clock.sleep(.01)
        self.status(7, 2)
        self.full()
        for _ in range(10):
            clock.sleep(.01)
            self.full()

    def frame(self, kind, payload):
        self.sequence += 1
        self.monitor.receive(Frame(kind, 1, self.sequence, 90_000_000+self.sequence*1000,
                                   payload), self.clock.now)

    def status(self, epoch, mode):
        self.event += 1
        self.frame(CONTROL_STATUS, fixtures.status_payload(
            epoch, mode=mode, hip=mode == 2, event=self.event, pending=1 << 9))

    def full(self, epoch=7, mode=2, **fields):
        self.frame(FULL_STATE, pose_payload(epoch, mode, **{**self.posture, **fields}))


def execute(*, peer_type=fixtures.Peer, control_mode='ground_trial', **kwargs):
    with patch.object(fixtures, 'Peer', peer_type), patch.object(
            ground, 'serve_ground', partial(ground.serve_ground, control_mode=control_mode)):
        return fixtures.execute(**kwargs)


def policy_path_checks():
    # Requests below the diagnostic cap retain the ordinary ground wire bytes.
    payloads = []
    for monitor_type in (ground.GroundMonitor, GroundTrialMonitor):
        clock = fixtures.Clock()
        with fake_time(clock):
            rig = Rig(clock, monitor_type, torque_scale=.25)
            payloads.append(rig.monitor.prepare(clock.now))
    assert payloads[0] is not None and payloads[0] == payloads[1]
    clock = fixtures.Clock()
    with fake_time(clock):
        rig = Rig(clock)
        prepared = rig.monitor.prepare(clock.now)
        for _ in range(3):
            clock.sleep(.01)
            rig.full()
            prepared = rig.monitor.prepare(clock.now)
            assert rig.monitor.trial_started_at is None
            np.testing.assert_allclose(COMMAND_PAYLOAD.unpack(prepared)[5:7], [.8, -.8], atol=2e-8)
            np.testing.assert_allclose(rig.monitor.last_inference['raw_policy_torque_nm'], [2.24, -1.96], atol=1e-7)
            np.testing.assert_array_equal(rig.monitor.last_inference['requested_torque_nm'],
                                          COMMAND_PAYLOAD.unpack(prepared)[5:7])
            np.testing.assert_array_equal(rig.monitor.last_inference['limited_wheel_torque_nm'],
                                          COMMAND_PAYLOAD.unpack(prepared)[5:7])
        rig.monitor.begin_send(prepared)
        started = clock.now
        assert rig.monitor.trial_started_at == started and rig.monitor.counts['command_run'] == 0
        rig.monitor.mark_sent(prepared, clock.now)
        clock.sleep(.01)
        rig.full(velocity=(5., -4.))
        rig.runtime.sign = -1
        reverse = rig.monitor.prepare(clock.now)
        np.testing.assert_allclose(COMMAND_PAYLOAD.unpack(reverse)[5:7], [-.8, .8], atol=2e-8)
        np.testing.assert_allclose(rig.monitor.last_inference['raw_policy_torque_nm'], [-2.24, 1.96], atol=1e-7)
        np.testing.assert_array_equal(rig.runtime.last_observation[0, 14:16], [5., -4.])
        assert rig.monitor.completion_reason(started+4.999) is None
        assert rig.monitor.completion_reason(started+5.) == 'ground_trial_duration_complete'
        assert rig.monitor.prepare(started+5.) is None
        assert not rig.monitor.pending_is_current(reverse, started+5.)
        assert rig.monitor.trial_started_at == started
    print('PASS below-cap wire bytes, 0.8 Nm cap/raw logging, unchanged velocity, immediate reversal, no WAIT/slew')


class SpeedBatchPeer(fixtures.Peer):
    velocity = (20., 0.)

    def inject_fault(self):
        self.fault_injected = True
        self.incoming.append(self.full(velocity=self.velocity)+self.full())


class TiltBatchPeer(fixtures.Peer):
    def inject_fault(self):
        self.fault_injected = True
        self.incoming.append(self.full(roll=math.radians(20.1))+self.full())


def guard_checks():
    for velocity in ((20., 0.), (-20., 0.), (0., 20.), (0., -20.)):
        with patch.object(SpeedBatchPeer, 'velocity', velocity):
            peer, _, records, result = execute(peer_type=SpeedBatchPeer, fault='custom')
        assert result['fault'] and 'ground_trial_wheel_speed_limit' in result['exit_reason'], result
        assert len(fixtures.commands(peer, 2)) == 2
        fixtures.assert_stop(peer, result)
        assert any(row['full'] and max(map(abs, row['full']['wheel_velocity_rad_s'])) == 0.
                   and row['run_abort_reason'] and 'ground_trial_wheel_speed_limit' in row['run_abort_reason']
                   for kind, row in records if kind == 'full_state')
    peer, _, _, result = execute(peer_type=TiltBatchPeer, fault='custom')
    assert result['fault'] and 'ground_trial_tilt_limit' in result['exit_reason'], result
    fixtures.assert_stop(peer, result)
    peer, runtime, _, result = execute(stance={'roll': math.radians(10.1)})
    assert not fixtures.commands(peer, 2) and runtime.calls == 0
    fixtures.assert_stop(peer, result)
    clock = fixtures.Clock()
    with fake_time(clock):
        rig = Rig(clock)
        first = rig.monitor.prepare(clock.now)
        rig.monitor.begin_send(first)
        rig.monitor.mark_sent(first, clock.now)
        clock.sleep(.01)
        rig.full()
        candidate = rig.monitor.prepare(clock.now)
        assert rig.monitor.pending_is_current(candidate, clock.now)
        rig.full(velocity=(0., -20.))
        rig.full()
        assert not rig.monitor.pending_is_current(candidate, clock.now)
        assert rig.monitor.run_abort_reason == 'ground_trial_wheel_speed_limit'
    print('PASS positive/negative either-wheel stop, tilt/startup gates, same-batch and pending latching')


def startup_window_regression():
    clock = fixtures.Clock()
    with fake_time(clock):
        # The observed failure had no wheel RUN: pitch -8.013 degrees, roll
        # 2.59 degrees, steady hips and zero wheel speed. It must now qualify.
        rig = Rig(clock, posture={'pitch': -.139857, 'roll': math.radians(2.59), 'q': .014})
        payload = rig.monitor.prepare(clock.now)
        assert payload is not None and rig.monitor.run_abort_reason is None
        rig.monitor.begin_send(payload)
        rig.monitor.mark_sent(payload, clock.now)
        assert rig.monitor.phase == 'RUN' and rig.monitor.counts['command_run'] == 1
        clock.sleep(.01)
        rig.full(pitch=math.radians(-20.1))
        rig.full(pitch=0.)
        assert rig.monitor.run_abort_reason == 'ground_trial_tilt_limit'
    clock = fixtures.Clock()
    with fake_time(clock):
        waiting = Rig(clock, posture={'pitch': math.radians(12.)})
        token = waiting.monitor.off_token
        assert token is not None and waiting.monitor.stable_since is None
        assert waiting.monitor.prepare(clock.now) is None
        assert waiting.monitor.off_token == token and waiting.monitor.run_abort_reason is None
        for _ in range(11):
            clock.sleep(.01)
            waiting.full(pitch=math.radians(8.))
        assert waiting.monitor.off_token == token
        assert waiting.monitor.prepare(clock.now) is not None
    print('PASS measured -8.013 degree start, 10-20 degree wait retains OFF, recovery qualifies, 20 degree stop latches')


class DeadlinePeer(fixtures.Peer):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.first_run_clock = None

    def send(self, raw):
        before = len(self.commands)
        super().send(raw)
        if (len(self.commands) != before and self.commands[-1]['values'][3] == 2
                and self.first_run_clock is None):
            self.first_run_clock = self.clock.now

    def receive(self, timeout=0):
        if (self.first_run_clock is not None and self.mode == 2 and
                self.clock.now >= self.first_run_clock+4.99):
            self.drop_data = True
        return super().receive(timeout)


class PendingDeadlinePeer(DeadlinePeer):
    crossed = False

    def receive(self, timeout=0):
        if (timeout == 0 and self.first_run_clock is not None and self.mode == 2
                and self.clock.now >= self.first_run_clock+4.98 and not self.crossed):
            self.clock.now = self.first_run_clock+5.001
            self.crossed = True
            return b''
        return super().receive(timeout)


class FaultAtDeadlinePeer(PendingDeadlinePeer):
    def receive(self, timeout=0):
        was_crossed = self.crossed
        data = super().receive(timeout)
        if self.crossed and not was_crossed:
            return self.full(dm_fault=1)+self.full()
        return data


class LargeTiltPeer(fixtures.Peer):
    def full(self, **overrides):
        fields = dict(roll=math.radians(35.), pitch=math.radians(-30.),
                      wheel=self.mode == 2 and self.last_run_epoch == self.epoch)
        fields.update(self.stance(self.elapsed) if callable(self.stance) else self.stance)
        fields.update(overrides)
        return self.frame(FULL_STATE, pose_payload(self.epoch, self.mode, **fields))


class HardwareFaultPeer(fixtures.Peer):
    def inject_fault(self):
        self.fault_injected = True
        self.incoming.append(self.full(dm_fault=1)+self.full())


def deadline_and_lifecycle_checks():
    for peer_type in (fixtures.Peer, DeadlinePeer, PendingDeadlinePeer):
        peer, _, _, result = execute(peer_type=peer_type, seconds=6.)
        runs, stops = fixtures.commands(peer, 2), fixtures.commands(peer, 0)
        assert result['exit_reason'] == 'ground_trial_duration_complete' and not result['fault'], result
        assert result['cycles'] == 1 and len(stops) == 1
        assert runs[-1]['at']-runs[0]['at'] < 5.
        assert 5. <= stops[0]['at']-runs[0]['at'] <= 5.005
        fixtures.assert_stop(peer, result)
    peer, _, _, result = execute(peer_type=FaultAtDeadlinePeer, seconds=6.)
    assert result['fault'] and 'dm_fault_mask' in result['exit_reason'], result
    fixtures.assert_stop(peer, result)
    for initial_rl in (False, True):
        peer, runtime, _, result = execute(check_only=True, initial_rl=initial_rl)
        assert not peer.commands and runtime.calls == 0 and result['stop_result'] is None
    peer, _, records, result = execute(seconds=.8, two_cycles=True)
    assert result['exit_reason'] == 'operator_off' and not result['fault'] and result['cycles'] == 1
    assert all(row['values'][-2] == 7 for row in fixtures.commands(peer, 2))
    fixtures.assert_stop(peer, result)
    for kind, row in records:
        if kind == 'command_sent':
            assert row['raw_policy_torque_nm'] is None if row['mode'] == 0 else row['raw_policy_torque_nm'] is not None
    peer, _, _, result = execute(partial_write=True)
    assert result['fault'] and result['counts']['run_write_attempts'] == 1 and result['counts']['command_run'] == 0
    assert result['snapshot']['trial_started_at'] is not None
    fixtures.assert_stop(peer, result)
    peer, _, _, result = execute(control_mode='ground', seconds=.62, two_cycles=True)
    assert result['cycles'] == 2 and not result['fault']
    fixtures.assert_stop(peer, result)
    print('PASS deadline/no-new-FULL/pre-send expiry, hardware-fault priority, STOP, check-only, one shot and ground isolation')


def unrestricted_tilt_and_duration_checks():
    peer, _, _, result = execute(peer_type=LargeTiltPeer, seconds=6.2)
    runs = fixtures.commands(peer, 2)
    assert not result['fault'] and result['exit_reason'] == 'stop_requested', result
    assert runs[-1]['at']-runs[0]['at'] > 5.
    assert all(row['values'][2] == 30 for row in runs)
    assert max(abs(value) for row in runs for value in row['values'][5:7]) <= .8+2e-8
    snapshot = result['snapshot']
    assert snapshot['startup_tilt_deg'] is None and snapshot['running_tilt_deg'] is None
    assert snapshot['ground_trial_limits']['run_duration_s'] is None
    assert not snapshot['ground_trial_duration_complete']
    fixtures.assert_stop(peer, result)
    clock = fixtures.Clock()
    with fake_time(clock):
        rig = Rig(clock, posture={'roll': math.radians(35.), 'pitch': math.radians(-30.)})
        payload = rig.monitor.prepare(clock.now)
        assert payload is not None and rig.monitor.run_abort_reason is None
        rig.monitor.begin_send(payload)
        rig.monitor.mark_sent(payload, clock.now)
        assert rig.monitor.completion_reason(clock.now+3600.) is None
        # Disabling the trial timer does not relax the source-frame lease or
        # permit an old command to be sent after its source age is too large.
        assert not rig.monitor.pending_is_current(payload, clock.now+.04)
        assert rig.monitor.prepare(clock.now+.04) is None
        assert 'known_late_reference' in rig.monitor.run_abort_reason
    for peer_type, fault, reason in (
            (SpeedBatchPeer, 'custom', 'ground_trial_wheel_speed_limit'),
            (HardwareFaultPeer, 'custom', 'dm_fault_mask'),
            (fixtures.Peer, 'crc', 'parser_error'),
            (fixtures.Peer, 'stall', 'known_late_reference')):
        peer, _, _, result = execute(peer_type=peer_type, fault=fault, seconds=.4)
        assert result['fault'] and reason in result['exit_reason'], result
        fixtures.assert_stop(peer, result)
    peer, _, _, result = execute(seconds=.8, two_cycles=True)
    assert result['exit_reason'] == 'operator_off' and not result['fault'] and result['cycles'] == 1
    fixtures.assert_stop(peer, result)
    print('PASS default no timer/tilt gate: fresh large-angle RUN beyond 5 seconds; TTL, speed, faults, link and OFF still stop')


def main():
    assert GROUND_TRIAL_LIMITS == {
        'policy_hz': 100, 'wheel_torque_cap_nm': .8, 'wheel_speed_stop_rad_s': 20.,
        'startup_tilt_deg': None, 'running_tilt_deg': None, 'run_duration_s': None,
        'wheel_radius_m': .03860195637,
    }
    # Optional limits remain meaningful; the default request disables only
    # attitude and duration checks, without deleting the bounded-mode behavior.
    with patch.dict(GROUND_TRIAL_LIMITS, {'startup_tilt_deg': 10., 'running_tilt_deg': 20.,
                                        'run_duration_s': 5.}):
        policy_path_checks()
        guard_checks()
        startup_window_regression()
        deadline_and_lifecycle_checks()
    unrestricted_tilt_and_duration_checks()
    print('GROUND_TRIAL_OK: stop boundaries checked offline; no physical speed-regulation or stability claim')


if __name__ == '__main__':
    main()
